"""Correlated, bounded parking contracts; independent of ROS and robot SDK."""

import math

PARKING_HEADING_LIMIT = 0.20
TABLE_FACING_TOLERANCE = math.radians(5.0)


def angle_difference(target, current):
    return math.atan2(math.sin(target - current), math.cos(target - current))


def validate_region(value):
    if not isinstance(value, dict):
        raise ValueError('parking contract must be an object')
    if type(value.get('request_id')) is not int or value['request_id'] <= 0:
        raise ValueError('parking request ID is required')
    if type(value.get('episode_id')) is not int or not value.get('session_id'):
        raise ValueError('parking session and episode are required')
    center, half = value.get('center'), value.get('half_width')
    if (
        not isinstance(center, list)
        or len(center) != 3
        or not isinstance(half, list)
        or len(half) != 3
        or not all(
            isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
            for v in center + half
        )
    ):
        raise ValueError('parking bounds must be finite')
    if not (0 < half[0] <= 0.12 and 0 < half[1] <= 0.12 and 0 < half[2] <= 0.2):
        raise ValueError('parking region exceeds validated local scope')
    for key in ('created_at', 'timeout_seconds'):
        if not isinstance(value.get(key), (int, float)) or not math.isfinite(value[key]):
            raise ValueError('parking timing is required')
    if not 0 < value['timeout_seconds'] <= 30:
        raise ValueError('parking timeout exceeds local scope')
    if 'stop_tail_body' in value:
        tail = value['stop_tail_body']
        if (
            not isinstance(tail, list)
            or len(tail) != 3
            or not all(
                isinstance(v, (int, float))
                and not isinstance(v, bool)
                and math.isfinite(v)
                and abs(v) <= 0.15
                for v in tail
            )
        ):
            raise ValueError('stop tail exceeds calibrated local scope')
    policy = value.get('capture_policy', 'calibrated')
    if policy not in ('calibrated', 'measured_forward'):
        raise ValueError('unknown parking capture policy')
    if policy == 'measured_forward' and value.get('approach_speed') != 0.2:
        raise ValueError('measured forward entry requires its bounded speed')
    if value.get('approach_speed') == 0.2 and policy != 'measured_forward':
        raise ValueError('forward entry speed requires measured capture')
    if 'approach_speed' in value and value['approach_speed'] not in (0.08, 0.2, 0.3):
        raise ValueError('approach speed has no completed calibration')
    fore = value.get('approach_forward_speed', 0.0)
    heading_held = 'approach_angular_bias' in value or 'approach_yaw_gain' in value
    bounded_compound = (
        heading_held and type(fore) in (int, float) and math.isfinite(fore) and -0.08 <= fore <= 0.0
    )
    if isinstance(fore, bool) or (
        fore not in (0.0, -0.03, -0.04, -0.05, -0.06, -0.08) and not bounded_compound
    ):
        raise ValueError('compound forward speed has no completed calibration')
    if fore and (
        value.get('approach_speed') != 0.3 or value.get('validated_support_phases') != [0]
    ):
        raise ValueError('compound motion requires calibrated lateral speed and support')
    phases = value.get('validated_support_phases', [0, 30])
    if (
        not isinstance(phases, list)
        or not phases
        or any(type(p) is not int or p not in (0, 30) for p in phases)
    ):
        raise ValueError('unvalidated support phase')
    models = value.get('support_tail_models', {})
    if not isinstance(models, dict):
        raise ValueError('invalid support tail models')
    for phase, tail in models.items():
        if (
            phase not in ('0', '30')
            or not isinstance(tail, list)
            or len(tail) != 3
            or not all(
                isinstance(v, (int, float))
                and not isinstance(v, bool)
                and math.isfinite(v)
                and abs(v) <= 0.15
                for v in tail
            )
        ):
            raise ValueError('unvalidated support tail')
    if heading_held:
        bias, gain = value.get('approach_angular_bias'), value.get('approach_yaw_gain')
        calibrated_motion = (
            value.get('approach_speed') == 0.08 and fore == 0 and phases == [0, 30]
        ) or (value.get('approach_speed') == 0.3 and bounded_compound and phases == [0])
        if (
            type(bias) not in (int, float)
            or type(gain) not in (int, float)
            or not math.isfinite(bias)
            or not math.isfinite(gain)
            or abs(bias) > 0.15
            or not 0 < gain <= 2
            or not calibrated_motion
            or not all(str(phase) in models for phase in phases)
            or not isinstance(value.get('calibration_source'), str)
            or not value['calibration_source']
        ):
            raise ValueError('heading compensation requires its complete bounded calibration')
    return value


def parking_heading_target(region):
    """Align so both the moving heading and measured stop tail fit the region."""
    fallback = region.get('stop_tail_body', [0.034, -0.039, -0.026])
    models = region.get('support_tail_models', {})
    tails = [
        models.get(str(phase), fallback)[2]
        for phase in region.get('validated_support_phases', [0, 30])
    ]
    tail = min(tails, key=abs)
    margin = region['half_width'][2] - abs(tail) * 0.5
    if margin <= 0:
        raise ValueError('Angular stop tail does not fit the validated parking region.')
    return region['center'][2] - tail * 0.5, margin


def approach_angular_command(region, yaw, gain_scale=1.0):
    """Apply the measured moving bias without lifting corrections to a turn step."""
    if 'approach_yaw_gain' not in region:
        return 0.0
    target = (
        parking_heading_target(region)[0]
        if region.get('approach_speed') == 0.3
        else region['center'][2]
    )
    value = region['approach_angular_bias'] + gain_scale * region['approach_yaw_gain'] * (
        angle_difference(target, yaw)
    )
    return max(-0.15, min(0.15, value))


def predicted_stops(region, pose, support):
    """Include every measured tail when moving heading feedback is enabled."""
    models = region.get('support_tail_models', {})
    fallback = region.get('stop_tail_body', [0.034, -0.039, -0.026])
    tails = [models.get(str(support), fallback)]
    if 'approach_yaw_gain' in region:
        tails.extend(
            models[str(phase)]
            for phase in region.get('validated_support_phases', [0, 30])
            if phase != support
        )
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return [
        (
            pose[0] + c * tail[0] - s * tail[1],
            pose[1] + s * tail[0] + c * tail[1],
            pose[2] + tail[2],
        )
        for tail in tails
    ]


def local_error(region, pose):
    x, y, yaw = region['center']
    dx, dy = pose[0] - x, pose[1] - y
    return (
        math.cos(yaw) * dx + math.sin(yaw) * dy,
        -math.sin(yaw) * dx + math.cos(yaw) * dy,
        angle_difference(pose[2], yaw),
    )


def contains(region, pose):
    return all(
        abs(error) <= limit for error, limit in zip(local_error(region, pose), region['half_width'])
    )


def matches(region, request_id, control, now):
    return (
        region['request_id'] == request_id
        and region['session_id'] == control.get('session_id')
        and region['episode_id'] == control.get('episode_id')
        and 0 <= now - region['created_at'] <= 2.0
    )


def predicted_support_phase(control, age, delay=0.04, steps_per_second=200.0):
    cycle = control.get('gait_cycle_steps', 0)
    phase = control.get('gait_phase', -1)
    if type(cycle) is not int or cycle <= 0 or type(phase) is not int or not 0 <= phase < cycle:
        raise ValueError('fresh gait phase unavailable')
    if not math.isfinite(age) or not 0 <= age < 0.5:
        raise ValueError('gait phase stale')
    if (
        type(steps_per_second) not in (int, float)
        or not math.isfinite(steps_per_second)
        or steps_per_second < 0
    ):
        raise ValueError('physical gait rate unavailable')
    # Age and transport delay use wall seconds. The physical gait rate must
    # include Unity's actual realtime factor when physics runs below 1x.
    predicted = (phase + (age + delay) * steps_per_second) % cycle
    return cycle // 2 if 2.0 < predicted <= cycle // 2 + 2.0 else 0
