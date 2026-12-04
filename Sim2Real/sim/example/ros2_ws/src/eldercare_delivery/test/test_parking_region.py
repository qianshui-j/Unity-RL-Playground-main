import copy
import math

import pytest

from eldercare_delivery.navigation import parking_region as MODULE
from eldercare_delivery.navigation.parking_region import (
    contains,
    matches,
    validate_region,
    predicted_support_phase,
)


def region():
    return dict(
        request_id=7,
        session_id='player',
        episode_id=2,
        created_at=10.0,
        timeout_seconds=20.0,
        center=[1.0, 2.0, 1.5707963267948966],
        half_width=[0.03, 0.02, 0.06],
    )


def test_region_uses_the_grasp_heading_and_wrapped_angles():
    r = region()
    assert contains(r, [1.019, 2.029, r['center'][2] + 0.05])
    assert not contains(r, [1.021, 2.0, r['center'][2]])
    assert not contains(r, [1.0, 2.031, r['center'][2]])
    assert not contains(r, [1.0, 2.0, r['center'][2] + 0.061])
    assert contains(r, [1.0, 2.0, r['center'][2] + 6.283185307179586])


@pytest.mark.parametrize(
    'request_id,session,episode,now',
    [
        (8, 'player', 2, 10.1),
        (7, 'previous', 2, 10.1),
        (7, 'player', 1, 10.1),
        (7, 'player', 2, 12.01),
        (7, 'player', 2, 9.9),
    ],
)
def test_stale_or_other_episode_contract_never_matches(request_id, session, episode, now):
    assert not matches(region(), request_id, dict(session_id=session, episode_id=episode), now)


@pytest.mark.parametrize(
    'field,value',
    [
        ('request_id', False),
        ('episode_id', None),
        ('session_id', ''),
        ('center', [1.0, 2.0, float('nan')]),
        ('half_width', [0.03, 0.0, 0.06]),
        ('half_width', [0.03, 0.02, 0.3]),
        ('timeout_seconds', 0.0),
        ('timeout_seconds', 31.0),
        ('created_at', float('inf')),
        ('stop_tail_body', [0.02, float('nan'), 0.0]),
        ('stop_tail_body', [0.2, 0.0, 0.0]),
    ],
)
def test_invalid_contract_cannot_enable_parking(field, value):
    r = region()
    r[field] = value
    with pytest.raises(ValueError):
        validate_region(r)


def test_valid_contract_keeps_its_validated_bounds():
    r = region()
    before = copy.deepcopy(r)
    assert validate_region(r) == before
    assert matches(r, 7, dict(session_id='player', episode_id=2), 10.1)
    assert r == before


@pytest.mark.parametrize(
    'phase,age,expected',
    [(3, 0.014, 30), (26, 0.014, 0), (37, 0.045, 0), (27, 0.002, 0), (20, 0.03, 0), (12, 0.01, 30)],
)
def test_support_prediction_covers_the_transport_delay_instead_of_a_narrow_raw_window(
    phase, age, expected
):
    assert predicted_support_phase(dict(gait_phase=phase, gait_cycle_steps=60), age) == expected


@pytest.mark.parametrize(
    'control,age',
    [
        (dict(gait_phase=-1, gait_cycle_steps=60), 0.01),
        (dict(gait_phase=3, gait_cycle_steps=0), 0.01),
        (dict(gait_phase=3, gait_cycle_steps=60), 0.5),
        (dict(gait_phase=3, gait_cycle_steps=60), float('nan')),
    ],
)
def test_unknown_or_stale_gait_phase_cannot_select_a_stop(control, age):
    with pytest.raises(ValueError):
        predicted_support_phase(control, age)


def test_wall_age_is_scaled_to_physical_gait_time():
    control = dict(gait_phase=20, gait_cycle_steps=60)
    assert predicted_support_phase(control, 0.04, steps_per_second=200.0) == 0
    assert predicted_support_phase(control, 0.04, steps_per_second=100.0) == 30


@pytest.mark.parametrize('rate', [True, -1.0, math.nan, math.inf])
def test_invalid_physics_rate_cannot_select_a_stop(rate):
    with pytest.raises(ValueError, match='gait rate'):
        predicted_support_phase(
            dict(gait_phase=20, gait_cycle_steps=60), 0.04, steps_per_second=rate
        )


@pytest.mark.parametrize('fore', [-0.03, -0.04, -0.05, -0.06, -0.08])
def test_compound_contract_requires_a_completed_speed_and_support_calibration(fore):
    r = region()
    r.update(approach_forward_speed=fore, approach_speed=0.3, validated_support_phases=[0])
    assert validate_region(r) == r
    r['validated_support_phases'] = [30]
    with pytest.raises(ValueError, match='compound'):
        validate_region(r)


@pytest.mark.parametrize('fore', [True, float('nan'), -0.02, -0.1, 0.04])
def test_unmeasured_compound_speed_is_rejected(fore):
    r = region()
    r.update(approach_forward_speed=fore, approach_speed=0.3, validated_support_phases=[0])
    with pytest.raises(ValueError, match='calibration'):
        validate_region(r)


def compensated_region():
    r = region()
    r.update(
        approach_speed=0.08,
        approach_angular_bias=0.04,
        approach_yaw_gain=1.2,
        calibration_source='config/grasp/calibration/forward_heading_hold.json',
        support_tail_models={
            '0': [0.072, -0.019, -0.009],
            '30': [0.070, -0.021, 0.029],
        },
    )
    return r


def test_legacy_parking_does_not_invent_a_heading_compensation():
    r = region()
    assert MODULE.approach_angular_command(r, r['center'][2] - 0.02) == 0.0


@pytest.mark.parametrize('error,expected', [(0.0, 0.04), (0.02, 0.064), (-0.02, 0.016)])
def test_moving_heading_feedback_keeps_small_corrections_without_a_minimum_step(error, expected):
    r = compensated_region()
    assert MODULE.approach_angular_command(r, r['center'][2] - error) == pytest.approx(expected)


@pytest.mark.parametrize('error,expected', [(0.2, 0.15), (-0.2, -0.15)])
def test_heading_compensation_keeps_the_original_angular_command_limit(error, expected):
    r = compensated_region()
    assert MODULE.approach_angular_command(r, r['center'][2] - error) == pytest.approx(expected)


def test_heading_compensation_uses_the_shortest_angle_across_pi():
    r = compensated_region()
    r['center'][2] = math.pi - 0.01
    assert MODULE.approach_angular_command(r, -math.pi + 0.01) == pytest.approx(0.016)


@pytest.mark.parametrize(
    'key,value',
    [
        ('approach_angular_bias', True),
        ('approach_angular_bias', math.nan),
        ('approach_angular_bias', 0.16),
        ('approach_yaw_gain', True),
        ('approach_yaw_gain', math.inf),
        ('approach_yaw_gain', -1.0),
        ('approach_yaw_gain', 2.1),
        ('calibration_source', ''),
        ('approach_speed', 0.3),
        ('support_tail_models', {'0': [0.072, -0.019, -0.009]}),
    ],
)
def test_heading_compensation_requires_its_complete_bounded_calibration(key, value):
    r = compensated_region()
    r[key] = value
    with pytest.raises(ValueError, match='heading compensation'):
        validate_region(r)


def test_heading_control_checks_all_calibrated_stop_tails():
    r = compensated_region()
    pose = (0.0, 0.0, 0.0)
    stops = MODULE.predicted_stops(r, pose, 0)
    assert len(stops) == 2
    assert stops[0] == pytest.approx((0.072, -0.019, -0.009))
    assert stops[1] == pytest.approx((0.070, -0.021, 0.029))


def test_legacy_region_keeps_its_selected_support_tail():
    r = region()
    r['support_tail_models'] = {'0': [0.067, -0.006, 0.025], '30': [0.035, -0.033, -0.044]}
    assert MODULE.predicted_stops(r, (0.0, 0.0, 0.0), 30) == [(0.035, -0.033, -0.044)]


@pytest.mark.parametrize('forward', [0.0, -0.02, -0.04, -0.08])
def test_lateral_heading_hold_requires_its_measured_support_tail(forward):
    r = compensated_region()
    r.update(
        approach_speed=0.3,
        approach_forward_speed=forward,
        validated_support_phases=[0],
        support_tail_models={'0': [0.06, 0.01, -0.025]},
        calibration_source='config/grasp/calibration/lateral_heading_hold.json',
    )
    assert validate_region(r) == r
    assert len(MODULE.predicted_stops(r, (0.0, 0.0, 0.0), 0)) == 1
    del r['support_tail_models']['0']
    with pytest.raises(ValueError, match='heading compensation'):
        validate_region(r)


@pytest.mark.parametrize('forward', [-0.081, 0.01, math.nan, True])
def test_heading_feedback_cannot_expand_the_measured_compound_command_envelope(forward):
    r = compensated_region()
    r.update(
        approach_speed=0.3,
        approach_forward_speed=forward,
        validated_support_phases=[0],
        support_tail_models={'0': [0.06, 0.01, -0.025]},
    )
    with pytest.raises(ValueError):
        validate_region(r)


def test_lateral_heading_hold_preserves_the_measured_stop_tail_reserve():
    r = compensated_region()
    r.update(
        center=[0.0, 0.0, 0.0],
        half_width=[0.015, 0.015, 0.04],
        approach_speed=0.3,
        approach_forward_speed=-0.02,
        validated_support_phases=[0],
        support_tail_models={'0': [0.067, 0.009, -0.04]},
    )
    target, margin = MODULE.parking_heading_target(r)
    assert target == pytest.approx(0.02)
    assert margin == pytest.approx(0.02)
    assert MODULE.approach_angular_command(r, target) == pytest.approx(0.04)
    assert MODULE.approach_angular_command(r, 0.0) == pytest.approx(0.064)
    tail = r['support_tail_models']['0']
    pose = (
        -math.cos(target) * tail[0] + math.sin(target) * tail[1],
        -math.sin(target) * tail[0] - math.cos(target) * tail[1],
        target,
    )
    assert contains(r, MODULE.predicted_stops(r, pose, 0)[0])


@pytest.mark.parametrize('error, expected', [(0.02, 0.112), (0.20, 0.15), (-0.20, -0.15)])
def test_heading_gain_scale_keeps_bias_and_original_command_cap(error, expected):
    r = compensated_region()
    assert MODULE.approach_angular_command(
        r, r['center'][2] - error, gain_scale=3.0
    ) == pytest.approx(expected)


def test_measured_forward_capture_does_not_claim_a_stopping_calibration():
    r = region()
    r.update(capture_policy='measured_forward', approach_speed=0.2)
    assert validate_region(r) == r
    assert 'support_tail_models' not in r


@pytest.mark.parametrize(
    'policy,speed', [('measured_forward', 0.08), ('measured_forward', 0.3), ('calibrated', 0.2)]
)
def test_measured_and_calibrated_capture_speeds_cannot_be_interchanged(policy, speed):
    r = region()
    r.update(capture_policy=policy, approach_speed=speed)
    with pytest.raises(ValueError):
        validate_region(r)
