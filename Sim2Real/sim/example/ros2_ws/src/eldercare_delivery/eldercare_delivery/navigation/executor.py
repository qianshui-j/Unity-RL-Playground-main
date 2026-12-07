#!/usr/bin/env python3
"""Execute correlated ROS navigation goals using Nav2 and odometry feedback."""

import copy
from collections import deque
import json
import math
import time
from eldercare_delivery.navigation.turn_hold import TurnHold, TurnHoldConfig
from eldercare_delivery.navigation.parking_region import (
    PARKING_HEADING_LIMIT,
    TABLE_FACING_TOLERANCE,
    validate_region,
    contains as region_contains,
    local_error as region_local_error,
    matches as region_matches,
    predicted_support_phase,
    approach_angular_command,
    predicted_stops,
    parking_heading_target,
)
from eldercare_delivery.navigation.pause_clock import PauseClock
from eldercare_delivery.navigation.localization_input import BaseOdometryInput
from eldercare_delivery.navigation.tf_clock import ClockAwareBuffer

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import ClearEntireCostmap
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import TransformListener

from eldercare_delivery.msg import (
    NavigationCancel,
    NavigationGoal,
    NavigationStatus,
)


def validate_navigation_goal(message, expected_frame):
    if message.request_id == 0:
        return 'request_id must be nonzero'
    if message.mode not in (
        NavigationGoal.TARGET,
        NavigationGoal.TRANSIT,
        NavigationGoal.DIRECT,
        NavigationGoal.RETREAT,
        NavigationGoal.GRASP_ADJUST,
        NavigationGoal.CLEARANCE,
        NavigationGoal.FACE_TABLE,
        NavigationGoal.CENTER_TURN,
    ):
        return 'navigation mode must be TARGET, TRANSIT, DIRECT, RETREAT, GRASP_ADJUST, CLEARANCE, FACE_TABLE, or CENTER_TURN'
    if message.pose.header.frame_id != expected_frame:
        return f"goal frame must be '{expected_frame}', got '{message.pose.header.frame_id}'"
    pose = message.pose.pose
    values = (
        pose.position.x,
        pose.position.y,
        pose.position.z,
        pose.orientation.x,
        pose.orientation.y,
        pose.orientation.z,
        pose.orientation.w,
    )
    if not all(math.isfinite(value) for value in values):
        return 'goal pose contains a non-finite value'
    norm = sum(
        value * value
        for value in (
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        )
    )
    if norm < 0.5 or norm > 1.5:
        return 'goal orientation is not a normalized quaternion'
    return None


def result_state(status):
    if status == GoalStatus.STATUS_SUCCEEDED:
        return NavigationStatus.SUCCEEDED, 'Nav2 reached the requested pose.'
    if status == GoalStatus.STATUS_CANCELED:
        return NavigationStatus.CANCELED, 'Nav2 canceled the requested pose.'
    return NavigationStatus.FAILED, f'Nav2 finished with action status {status}.'


def yaw_from_quaternion(orientation):
    return math.atan2(
        2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
        1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z),
    )


def angle_difference(target, current):
    return math.atan2(math.sin(target - current), math.cos(target - current))


def staging_pose(final_pose, lead_distance):
    result = copy.deepcopy(final_pose)
    yaw = yaw_from_quaternion(final_pose.pose.orientation)
    result.pose.position.x -= math.cos(yaw) * lead_distance
    result.pose.position.y -= math.sin(yaw) * lead_distance
    return result


def gait_command(error, limit, minimum):
    """Map an error to the learned gait's non-zero operating range."""
    if abs(error) < 1e-6:
        return 0.0
    magnitude = min(limit, max(minimum, abs(error)))
    return math.copysign(magnitude, error)


def scaled_path_limits(limits, scale):
    if (
        len(limits) != 3
        or not math.isfinite(scale)
        or not 0.0 < scale <= 1.0
        or not all(
            math.isfinite(value) and 0.0 < value <= maximum
            for value, maximum in zip(limits, (1.2, 1.0, 1.0))
        )
    ):
        raise ValueError('cruise limits must fit the base envelope and scale must be in (0, 1]')
    return tuple(value * scale for value in limits)


def parking_heading_command(region, yaw, minimum):
    target, margin = parking_heading_target(region)
    error = angle_difference(target, yaw)
    if abs(error) <= margin:
        return 0.0
    return gait_command(1.2 * error, 0.15, min(minimum, 0.15))


def docking_translation_axis(current_pose, final_pose, position_tolerance, previous_axis=None):
    """Finish the selected axis; clear cross-track error before approaching furniture."""
    heading = yaw_from_quaternion(current_pose.orientation)
    dx = final_pose.position.x - current_pose.position.x
    dy = final_pose.position.y - current_pose.position.y
    errors = (
        math.cos(heading) * dx + math.sin(heading) * dy,
        -math.sin(heading) * dx + math.cos(heading) * dy,
    )
    deadband = position_tolerance * 0.5
    if previous_axis in (0, 1) and abs(errors[previous_axis]) > deadband:
        return previous_axis
    if previous_axis not in (0, 1) and errors[0] < -0.20:
        # Back out of the table plane before shifting along the furniture row.
        return 0
    return 1 if abs(errors[1]) > deadband else 0


def docking_command(
    current_pose,
    final_pose,
    limits,
    tolerances,
    minimums=(0.4, 0.3, 0.6),
    align_before_translation=False,
    terminal_angular_limit=0.25,
    terminal_lateral_limit=0.08,
    terminal_forward_limit=0.12,
    separate_translation_axes=False,
    rotation_minimum=0.0,
    yaw_gain=1.5,
    translation_axis=None,
):
    current_yaw = yaw_from_quaternion(current_pose.orientation)
    final_yaw = yaw_from_quaternion(final_pose.orientation)
    dx = final_pose.position.x - current_pose.position.x
    dy = final_pose.position.y - current_pose.position.y
    forward_error = math.cos(current_yaw) * dx + math.sin(current_yaw) * dy
    lateral_error = -math.sin(current_yaw) * dx + math.cos(current_yaw) * dy
    yaw_error = angle_difference(final_yaw, current_yaw)
    position_error = math.hypot(dx, dy)
    reached = position_error <= tolerances[0] and abs(yaw_error) <= tolerances[1]
    if reached:
        return (0.0, 0.0, 0.0), True

    if position_error <= 0.20:
        limits = tuple(
            min(limit, maximum)
            for limit, maximum in zip(
                limits, (terminal_forward_limit, terminal_lateral_limit, terminal_angular_limit)
            )
        )

    rotation_threshold = tolerances[1] if align_before_translation else max(0.25, tolerances[1])
    if abs(yaw_error) > rotation_threshold:
        return (
            0.0,
            0.0,
            gait_command(yaw_gain * yaw_error, limits[2], max(minimums[2], rotation_minimum)),
        ), False
    values = (
        0.0
        if abs(forward_error) <= tolerances[0] * 0.5
        else gait_command(forward_error, limits[0], minimums[0]),
        0.0
        if abs(lateral_error) <= tolerances[0] * 0.5
        else gait_command(lateral_error, limits[1], minimums[1]),
        gait_command(yaw_gain * yaw_error, limits[2], minimums[2])
        if abs(yaw_error) > tolerances[1] * (1.0 if align_before_translation else 0.5)
        else 0.0,
    )
    if separate_translation_axes and values[0] != 0.0 and values[1] != 0.0:
        axis = translation_axis
        if axis not in (0, 1):
            axis = 0 if abs(forward_error) >= abs(lateral_error) else 1
        values = (values[0], 0.0, values[2]) if axis == 0 else (0.0, values[1], values[2])
    return values, False


def measured_braking_capture(samples, current_pose, final_pose, tolerances):
    if len(samples) < 2:
        return False
    latest = samples[-1][0]
    recent = [sample for sample in samples if 0.0 <= latest - sample[0] <= 0.20]
    if len(recent) < 2:
        return False
    interval = recent[-1][0] - recent[0][0]
    if not math.isfinite(interval) or interval < 0.10:
        return False
    movement = (
        (recent[-1][1].position.x - recent[0][1].position.x) / interval,
        (recent[-1][1].position.y - recent[0][1].position.y) / interval,
    )
    delta = (
        final_pose.position.x - current_pose.position.x,
        final_pose.position.y - current_pose.position.y,
    )
    yaw_error = angle_difference(
        yaw_from_quaternion(final_pose.orientation),
        yaw_from_quaternion(current_pose.orientation),
    )
    yaw_speed = (
        angle_difference(
            yaw_from_quaternion(recent[-1][1].orientation),
            yaw_from_quaternion(recent[0][1].orientation),
        )
        / interval
    )
    if (
        not all(math.isfinite(value) for value in (*movement, *delta, yaw_error, yaw_speed))
        or (
            math.hypot(*delta) > tolerances[0]
            and sum(error * velocity for error, velocity in zip(delta, movement)) <= 0.0
        )
        or (abs(yaw_error) > tolerances[1] and yaw_error * yaw_speed <= 0.0)
    ):
        return False
    distance = math.hypot(*movement) * 0.35
    scale = min(0.35, 0.06 / math.hypot(*movement)) if distance > 0.0 else 0.0
    angular_tail = max(-0.18, min(0.18, yaw_speed * 0.35))
    return (
        math.hypot(*(error - velocity * scale for error, velocity in zip(delta, movement)))
        <= tolerances[0]
        and abs(angle_difference(yaw_error, angular_tail)) <= tolerances[1]
    )


def guard_docking_translation(current_pose, final_pose, values, position_tolerance):
    heading = yaw_from_quaternion(current_pose.orientation)
    delta_x = final_pose.position.x - current_pose.position.x
    delta_y = final_pose.position.y - current_pose.position.y
    errors = (
        math.cos(heading) * delta_x + math.sin(heading) * delta_y,
        -math.sin(heading) * delta_x + math.cos(heading) * delta_y,
    )
    translation = tuple(
        value if abs(error) > position_tolerance * 0.5 and value * error > 0.0 else 0.0
        for value, error in zip(values[:2], errors)
    )
    return (*translation, values[2])


def mean_docking_pose(samples, current_pose):
    result = copy.deepcopy(current_pose)
    if len(samples) < 2 or samples[-1][0] - samples[0][0] < 0.5:
        return result, False
    result.position.x = sum(sample[1].position.x for sample in samples) / len(samples)
    result.position.y = sum(sample[1].position.y for sample in samples) / len(samples)
    return result, True


def retreat_docking_command(
    current_pose,
    final_pose,
    limits,
    tolerances,
    minimums,
    maximums=(0.10, 0.06, 0.20),
    yaw_gain=1.5,
):
    retreat_limits = tuple(min(limit, maximum) for limit, maximum in zip(limits, maximums))
    control_tolerances = (tolerances[0], min(tolerances[1], 0.10))
    return docking_command(
        current_pose, final_pose, retreat_limits, control_tolerances, minimums, yaw_gain=yaw_gain
    )


def retreat_requires_braking(previous, requested):
    if any(initial * final < -1e-4 for initial, final in zip(previous, requested)):
        return True
    return (
        max(abs(value) for value in previous) > 1e-6
        and max(abs(value) for value in requested) > 1e-6
        and abs(sum(initial * final for initial, final in zip(previous, requested))) < 1e-6
    )


def docking_requires_braking(previous, requested):
    previous_translation = math.hypot(*previous[:2])
    requested_translation = math.hypot(*requested[:2])
    if previous_translation > 1e-6 and requested_translation > 1e-6:
        return sum(initial * final for initial, final in zip(previous[:2], requested[:2])) <= 1e-6
    if previous_translation <= 1e-6 and requested_translation <= 1e-6:
        return previous[2] * requested[2] < -1e-4
    return (
        max(abs(value) for value in previous) > 1e-6
        and max(abs(value) for value in requested) > 1e-6
    )


def docking_calibration_key(message, include_direct=False):
    if include_direct and message.mode == NavigationGoal.DIRECT:
        pose = message.pose.pose
        return (
            'DIRECT',
            message.pose.header.frame_id,
            pose.position.x,
            pose.position.y,
            pose.position.z,
            yaw_from_quaternion(pose.orientation),
        )
    if message.mode != NavigationGoal.TARGET:
        return None
    pose = message.pose.pose
    return (
        message.pose.header.frame_id,
        pose.position.x,
        pose.position.y,
        pose.position.z,
        yaw_from_quaternion(pose.orientation),
    )


def docking_stop_bias(captured, stopped):
    delta_x = stopped.position.x - captured.position.x
    delta_y = stopped.position.y - captured.position.y
    distance = math.hypot(delta_x, delta_y)
    scale = min(1.0, 0.06 / distance) if distance > 0.0 else 1.0
    delta_yaw = angle_difference(
        yaw_from_quaternion(stopped.orientation), yaw_from_quaternion(captured.orientation)
    )
    return delta_x * scale, delta_y * scale, max(-0.08, min(0.08, delta_yaw))


def docking_capture_goal(final_pose, bias):
    goal = copy.deepcopy(final_pose)
    goal.position.x -= bias[0]
    goal.position.y -= bias[1]
    heading = yaw_from_quaternion(final_pose.orientation) - bias[2]
    goal.orientation.x = goal.orientation.y = 0.0
    goal.orientation.z = math.sin(heading / 2.0)
    goal.orientation.w = math.cos(heading / 2.0)
    return goal


def docking_motion_bias(
    current_pose, final_pose, learned_bias, tolerances, learned_motion=(0.0, 0.0, 0.0)
):
    delta_x = final_pose.position.x - current_pose.position.x
    delta_y = final_pose.position.y - current_pose.position.y
    distance = math.hypot(delta_x, delta_y)
    measured_distance = math.hypot(*learned_bias[:2])
    motion_distance = math.hypot(*learned_motion[:2])
    aligned = (
        motion_distance > 1e-6
        and distance > tolerances[0]
        and delta_x * learned_motion[0] + delta_y * learned_motion[1]
        > 0.5 * distance * motion_distance
    )
    magnitude = (
        min(0.06, measured_distance, max(0.0, distance - tolerances[0] * 0.5)) if aligned else 0.0
    )
    scale = magnitude / measured_distance if measured_distance > 0.0 else 0.0
    planar = (learned_bias[0] * scale, learned_bias[1] * scale)
    yaw_error = angle_difference(
        yaw_from_quaternion(final_pose.orientation), yaw_from_quaternion(current_pose.orientation)
    )
    angular = math.copysign(
        min(0.08, abs(learned_bias[2]), max(0.0, abs(yaw_error) - tolerances[1] * 0.5)),
        learned_bias[2],
    )
    if abs(yaw_error) <= tolerances[1] or yaw_error * learned_motion[2] <= 0.0:
        angular = 0.0
    return (*planar, angular)


def settling_recovery_command(current_pose, final_pose, previous, minimums, tolerances, duration):
    dx = final_pose.position.x - current_pose.position.x
    dy = final_pose.position.y - current_pose.position.y
    heading = yaw_from_quaternion(current_pose.orientation)
    yaw_error = angle_difference(yaw_from_quaternion(final_pose.orientation), heading)
    if math.hypot(dx, dy) > tolerances[0] or abs(yaw_error) > tolerances[1]:
        return None
    values = tuple(
        math.copysign(min(minimum, cap), velocity) if abs(velocity) > 1e-6 else 0.0
        for velocity, minimum, cap in zip(previous[:2], minimums[:2], (0.08, 0.06))
    ) + (0.0,)
    world_x = math.cos(heading) * values[0] - math.sin(heading) * values[1]
    world_y = math.sin(heading) * values[0] + math.cos(heading) * values[1]
    if world_x * dx + world_y * dy <= 0.0:
        return None
    predicted_error = math.hypot(dx - duration * world_x, dy - duration * world_y)
    if predicted_error >= math.hypot(dx, dy) or predicted_error > tolerances[0]:
        return None
    return values


def odometry_is_stable(odometry, linear_limit, angular_limit):
    linear = odometry.twist.twist.linear
    angular = odometry.twist.twist.angular
    return (
        math.sqrt(linear.x * linear.x + linear.y * linear.y) <= linear_limit
        and abs(angular.z) <= angular_limit
    )


def physical_control_is_stable(control):
    speeds = (control.get('root_speed_mps'), control.get('root_angular_speed_radps'))
    return (
        control.get('standing') is True
        and control.get('hardware_ready') is True
        and control.get('state') == 'running'
        and all(type(value) in (int, float) and math.isfinite(value) for value in speeds)
        and 0 <= speeds[0] < 0.02
        and 0 <= speeds[1] < 0.05
    )


def docking_motion_is_stable(node):
    if not odometry_is_stable(
        node.latest_odometry, node.docking_stable_linear_speed, node.docking_stable_angular_speed
    ):
        return False
    if not getattr(node, 'require_physical_stop', False):
        return True
    return 0 <= time.monotonic() - getattr(
        node, 'latest_control_at', 0.0
    ) < 0.5 and physical_control_is_stable(getattr(node, 'latest_control', {}))


def physical_handoff_is_ready(node, now):
    if not getattr(node, 'require_physical_stop', False):
        return True
    since = getattr(node, 'physical_stop_since', None)
    return (
        since is not None
        and docking_motion_is_stable(node)
        and now - since >= node.docking_stable_seconds
    )


def gait_motion_is_settled(control):
    amplitude = control.get('gait_amplitude', 0.0)
    return type(amplitude) in (int, float) and math.isfinite(amplitude) and 0 <= amplitude <= 1.0


def navigation_pose_is_quiet(node):
    """Bounded idle pose for navigation waypoints, never an arm handoff."""
    control = getattr(node, 'latest_control', {})
    tilt = control.get('root_tilt_deg')
    mode = getattr(node, 'active_docking_mode', None)
    enabled = (mode == NavigationGoal.DIRECT and getattr(node, 'direct_separate_axes', False)) or (
        mode == NavigationGoal.TRANSIT and getattr(node, 'transit_use_pose_stop', False)
    )
    if (
        not enabled
        or getattr(node, 'parking_region', None) is not None
        or not 0 <= time.monotonic() - getattr(node, 'latest_control_at', 0.0) < 0.5
        or control.get('state') != 'running'
        or control.get('hardware_ready') is not True
        or not gait_motion_is_settled(control)
        or type(tilt) not in (int, float)
        or not 0 <= tilt < 3.0
    ):
        return False
    samples = list(getattr(node, 'docking_pose_samples', ()))
    if len(samples) < 2 or not 0.75 <= samples[-1][0] - samples[0][0] <= 1.1:
        return False
    positions = [sample[1].position for sample in samples]
    span = math.hypot(
        max(p.x for p in positions) - min(p.x for p in positions),
        max(p.y for p in positions) - min(p.y for p in positions),
    )
    yaw = yaw_from_quaternion(samples[-1][1].orientation)
    return span <= 0.04 and all(
        abs(angle_difference(yaw_from_quaternion(pose.orientation), yaw)) <= 0.05
        for _, pose in samples
    )


def parking_motion_is_quiet(node):
    return (
        gait_motion_is_settled(node.latest_control)
        and docking_motion_is_stable(node)
        and node.latest_control.get('owner') == ''
    )


def parking_stand_is_ready(node, now):
    return parking_motion_is_quiet(node) and physical_handoff_is_ready(node, now)


def precision_progress(start, current, goal):
    """Separate motion toward the goal from sway and rotation."""
    gx, gy = goal.position.x - start.position.x, goal.position.y - start.position.y
    dx, dy = current.position.x - start.position.x, current.position.y - start.position.y
    distance = math.hypot(gx, gy)
    initial_yaw_error = angle_difference(
        yaw_from_quaternion(goal.orientation), yaw_from_quaternion(start.orientation)
    )
    yaw_error = angle_difference(
        yaw_from_quaternion(goal.orientation), yaw_from_quaternion(current.orientation)
    )
    return {
        'initial_distance_m': distance,
        'displacement_m': math.hypot(dx, dy),
        'progress_m': (dx * gx + dy * gy) / distance if distance > 1e-9 else 0.0,
        'cross_track_m': (dy * gx - dx * gy) / distance if distance > 1e-9 else math.hypot(dx, dy),
        'goal_error_m': math.hypot(gx - dx, gy - dy),
        'initial_yaw_error_rad': initial_yaw_error,
        'yaw_error_rad': yaw_error,
        'yaw_improvement_rad': abs(initial_yaw_error) - abs(yaw_error),
    }


def arrival_yaw_tail(samples):
    """Bound a short braking prediction from measured odometry, never gait phase."""
    if len(samples) < 2:
        return 0.0
    recent = [sample for sample in samples if 0.0 <= samples[-1][0] - sample[0] <= 0.25]
    if len(recent) < 2:
        return 0.0
    interval = recent[-1][0] - recent[0][0]
    if not math.isfinite(interval) or interval < 0.10:
        return 0.0
    rate = (
        angle_difference(
            yaw_from_quaternion(recent[-1][1].orientation),
            yaw_from_quaternion(recent[0][1].orientation),
        )
        / interval
    )
    return max(-0.10, min(0.10, rate * 0.35)) if math.isfinite(rate) else 0.0


def transit_arrival_command(
    current_pose,
    final_pose,
    position_tolerance,
    capture_distance=0.08,
    capture_yaw=0.06,
    allow_reverse=False,
    yaw_tail=0.0,
):
    """Approach a central pose while turning, with one final braking capture."""
    yaw = yaw_from_quaternion(current_pose.orientation)
    measured_error = angle_difference(yaw_from_quaternion(final_pose.orientation), yaw)
    error = angle_difference(measured_error, yaw_tail)
    dx = final_pose.position.x - current_pose.position.x
    dy = final_pose.position.y - current_pose.position.y
    distance = math.hypot(dx, dy)
    forward = math.cos(yaw) * dx + math.sin(yaw) * dy
    lateral = -math.sin(yaw) * dx + math.cos(yaw) * dy
    if (
        distance <= min(capture_distance, position_tolerance)
        and abs(lateral) <= 0.03
        and abs(error) <= capture_yaw
        and abs(measured_error) <= capture_yaw + 0.04
    ):
        return (0.0, 0.0, 0.0), True
    # Reserve approach travel for heading convergence; correct overshoot
    # continuously when reverse arrival is enabled.
    speed = min(0.25, max(0.08, distance / (1.0 + abs(error) / 0.30)))
    vx = min(speed, max(0.08, 0.8 * forward)) if forward > 0.03 else 0.0
    if allow_reverse and forward < -0.03:
        vx = -min(speed, max(0.08, -0.8 * forward))
    vy = max(-0.12, min(0.12, 2.0 * lateral)) if abs(lateral) > 0.015 else 0.0
    angular = (
        gait_command(2.0 * error, 0.30 if distance <= 0.35 else 0.60, 0.15)
        if abs(error) > min(0.03, capture_yaw * 0.5)
        else 0.0
    )
    return (vx, vy, angular), False


def path_follow_command(
    current_pose,
    path_poses,
    index,
    lookahead,
    limits,
    waypoint_tolerance,
    minimums=(0.4, 0.3, 0.6),
    heading_tolerance=2.35,
    stable_tracking=False,
    reverse=False,
    turn_max_angular=None,
    heading_reference=None,
    tracking_yaw_gain=1.25,
):
    """Return an odom-feedback command and the next path index."""
    if not path_poses:
        return (0.0, 0.0, 0.0), index, True

    current = current_pose.position
    index = max(0, min(index, len(path_poses) - 1))
    index = min(
        range(index, len(path_poses)),
        key=lambda candidate: math.hypot(
            path_poses[candidate].pose.position.x - current.x,
            path_poses[candidate].pose.position.y - current.y,
        ),
    )
    while index < len(path_poses) - 1:
        point = path_poses[index].pose.position
        if math.hypot(point.x - current.x, point.y - current.y) >= lookahead:
            break
        index += 1

    target = path_poses[index].pose
    dx = target.position.x - current.x
    dy = target.position.y - current.y
    distance = math.hypot(dx, dy)
    final = index == len(path_poses) - 1
    if final and distance <= waypoint_tolerance:
        return (0.0, 0.0, 0.0), index, True

    current_yaw = yaw_from_quaternion(current_pose.orientation)
    desired_yaw = math.atan2(dy, dx)
    if heading_reference is not None:
        desired_yaw = heading_reference
    if reverse:
        desired_yaw = angle_difference(desired_yaw, math.pi)
    yaw_error = angle_difference(desired_yaw, current_yaw)
    forward_error = math.cos(current_yaw) * dx + math.sin(current_yaw) * dy
    lateral_error = -math.sin(current_yaw) * dx + math.cos(current_yaw) * dy
    if abs(yaw_error) > heading_tolerance:
        return (
            (
                0.0,
                0.0,
                gait_command(
                    1.5 * yaw_error,
                    limits[2] if turn_max_angular is None else turn_max_angular,
                    minimums[2],
                ),
            ),
            index,
            False,
        )
    # X02 can walk laterally while turning. Blend all three axes so ordinary
    # path corners become continuous arcs; reserve turn-in-place for targets
    # that are effectively behind the robot.
    angular_deadband = 0.08 if stable_tracking else min(0.03, minimums[2] * 0.5)
    angular_command = (
        gait_command(
            (tracking_yaw_gain if stable_tracking else 1.25) * yaw_error, limits[2], minimums[2]
        )
        if abs(yaw_error) > angular_deadband
        else 0.0
    )
    translation_speed = min(limits[0], distance) if final else limits[0]
    if stable_tracking:
        sine = abs(math.sin(yaw_error))
        # Follow the turn we actually command, rather than assuming maximum yaw
        # while requesting a much weaker heading correction.
        curve_speed = (
            abs(angular_command) * distance / (2.0 * sine)
            if angular_command and sine > 1e-6
            else translation_speed
        )
        translation_speed = min(translation_speed, curve_speed)
    else:
        translation_speed *= max(0.25, 1.0 - abs(yaw_error) / heading_tolerance)
    translation_scale = translation_speed / distance if distance > 1e-6 else 0.0
    lateral_deadband = waypoint_tolerance if stable_tracking else waypoint_tolerance * 0.25
    values = (
        gait_command(translation_scale * forward_error, limits[0], minimums[0])
        if (forward_error < 0.0 if reverse else forward_error > 0.0)
        else 0.0,
        gait_command(translation_scale * lateral_error, limits[1], minimums[1])
        if abs(lateral_error) > lateral_deadband
        else 0.0,
        angular_command,
    )
    return values, index, False


def _occupancy_grid_value_to_nav2_cost(value):
    if value < 0:
        return None
    if value == 0:
        return 0
    if value >= 100:
        return 254
    if value == 99:
        return 253
    return int(round(1.0 + (value - 1) * 251.0 / 97.0))


def costmap_cell_cost(costmap, x, y):
    """Sample a map point from OccupancyGrid or nav2_msgs/Costmap on Nav2's 0..254 scale."""
    if costmap is None or not (math.isfinite(x) and math.isfinite(y)):
        return None
    data = getattr(costmap, 'data', None)
    if not data:
        return None
    if hasattr(costmap, 'info'):
        info = costmap.info
        width = int(info.width)
        height = int(info.height)
        resolution = float(info.resolution)
        origin = info.origin
        is_occupancy_grid = True
    elif hasattr(costmap, 'metadata'):
        meta = costmap.metadata
        width = int(meta.size_x)
        height = int(meta.size_y)
        resolution = float(meta.resolution)
        origin = meta.origin
        is_occupancy_grid = False
    else:
        return None
    if width <= 0 or height <= 0 or not math.isfinite(resolution) or resolution <= 0.0:
        return None
    if len(data) < width * height:
        return None
    dx = x - float(origin.position.x)
    dy = y - float(origin.position.y)
    orientation = getattr(origin, 'orientation', None)
    if orientation is not None and (
        abs(float(orientation.x)) > 1e-9
        or abs(float(orientation.y)) > 1e-9
        or abs(float(orientation.z)) > 1e-9
    ):
        origin_yaw = yaw_from_quaternion(orientation)
        cos_y = math.cos(origin_yaw)
        sin_y = math.sin(origin_yaw)
        local_x = cos_y * dx + sin_y * dy
        local_y = -sin_y * dx + cos_y * dy
    else:
        local_x, local_y = dx, dy
    col = math.floor(local_x / resolution)
    row = math.floor(local_y / resolution)
    if col < 0 or col >= width or row < 0 or row >= height:
        return None
    raw = int(data[row * width + col])
    if is_occupancy_grid:
        return _occupancy_grid_value_to_nav2_cost(raw)
    if raw < 0 or raw >= 255:
        return None
    return raw


def _costmap_resolution(costmap):
    if hasattr(costmap, 'info'):
        resolution = float(costmap.info.resolution)
    elif hasattr(costmap, 'metadata'):
        resolution = float(costmap.metadata.resolution)
    else:
        return 0.05
    return resolution if math.isfinite(resolution) and resolution > 0.0 else 0.05


def _iter_path_samples(path_poses, path_index, lookahead_m, step_m):
    if not path_poses or lookahead_m <= 0.0:
        return
    start = max(0, min(path_index, len(path_poses) - 1))
    prev = path_poses[start].pose.position
    yield prev.x, prev.y, 0.0
    traveled = 0.0
    step = max(step_m, 0.01)
    for idx in range(start + 1, len(path_poses)):
        curr = path_poses[idx].pose.position
        seg = math.hypot(curr.x - prev.x, curr.y - prev.y)
        if seg <= 1e-9:
            prev = curr
            continue
        remaining_budget = lookahead_m - traveled
        if remaining_budget <= 0.0:
            break
        clipped = min(seg, remaining_budget)
        subdivisions = max(1, math.ceil(clipped / step))
        for sub in range(1, subdivisions + 1):
            frac = (clipped * (sub / subdivisions)) / seg
            px = prev.x + (curr.x - prev.x) * frac
            py = prev.y + (curr.y - prev.y) * frac
            yield px, py, traveled + seg * frac
        traveled += seg
        prev = curr
        if traveled >= lookahead_m:
            break


def path_is_blocked_ahead(
    costmap,
    path_poses,
    path_index,
    lookahead_m,
    lethal_cost,
    goal_pose=None,
    goal_ignore_radius_m=0.0,
):
    """Check whether the upcoming path segment intersects a lethal/inscribed costmap cell."""
    if costmap is None or not path_poses or lookahead_m <= 0.0:
        return False, None
    step = max(_costmap_resolution(costmap) * 0.5, 0.025)
    for px, py, dist in _iter_path_samples(path_poses, path_index, lookahead_m, step):
        if (
            goal_pose is not None
            and goal_ignore_radius_m > 0.0
            and math.hypot(px - goal_pose.position.x, py - goal_pose.position.y)
            <= goal_ignore_radius_m
        ):
            continue
        cost = costmap_cell_cost(costmap, px, py)
        if cost is not None and cost >= lethal_cost:
            return True, dist
    return False, None


def path_peak_cost(
    costmap,
    path_poses,
    path_index,
    lookahead_m,
    goal_pose=None,
    goal_ignore_radius_m=0.0,
):
    """Return the maximum known cost (0..254) along the upcoming path segment."""
    if costmap is None or not path_poses or lookahead_m <= 0.0:
        return 0
    step = max(_costmap_resolution(costmap) * 0.5, 0.025)
    peak = 0
    for px, py, _ in _iter_path_samples(path_poses, path_index, lookahead_m, step):
        if (
            goal_pose is not None
            and goal_ignore_radius_m > 0.0
            and math.hypot(px - goal_pose.position.x, py - goal_pose.position.y)
            <= goal_ignore_radius_m
        ):
            continue
        cost = costmap_cell_cost(costmap, px, py)
        if cost is not None and cost > peak:
            peak = cost
    return peak


def nearest_forward_path_index(current_pose, path_poses):
    """Find the closest waypoint index along path_poses to current_pose."""
    if not path_poses or current_pose is None:
        return 0
    cx = current_pose.position.x
    cy = current_pose.position.y
    return min(
        range(len(path_poses)),
        key=lambda candidate: math.hypot(
            path_poses[candidate].pose.position.x - cx,
            path_poses[candidate].pose.position.y - cy,
        ),
    )


def remaining_path_length(path_poses, start_index, current_pose=None):
    """Return the remaining polyline length from current_pose through path_poses[start_index:]."""
    if not path_poses:
        return 0.0
    index = max(0, min(start_index, len(path_poses) - 1))
    total = 0.0
    if current_pose is not None:
        first = path_poses[index].pose.position
        total += math.hypot(first.x - current_pose.position.x, first.y - current_pose.position.y)
    for idx in range(index + 1, len(path_poses)):
        a = path_poses[idx - 1].pose.position
        b = path_poses[idx].pose.position
        total += math.hypot(b.x - a.x, b.y - a.y)
    return total


def should_accept_replan(
    current_blocked,
    old_poses,
    old_index,
    new_poses,
    current_pose,
    costmap,
    lookahead_m,
    improvement_margin_m,
    lethal_cost,
    goal_pose=None,
    goal_ignore_radius_m=0.0,
    high_cost_threshold=180,
    cost_drop_margin=40,
):
    """Decide whether to switch from old_poses to new_poses with anti-oscillation hysteresis."""
    if not new_poses:
        return False, 'empty_path'
    new_index = nearest_forward_path_index(current_pose, new_poses)
    new_blocked, _ = path_is_blocked_ahead(
        costmap,
        new_poses,
        new_index,
        lookahead_m,
        lethal_cost,
        goal_pose=goal_pose,
        goal_ignore_radius_m=goal_ignore_radius_m,
    )
    if current_blocked:
        if new_blocked:
            return False, 'candidate_also_blocked'
        return True, 'blocked_detour'
    if new_blocked:
        return False, 'candidate_blocked'
    old_length = remaining_path_length(old_poses, old_index, current_pose)
    new_length = remaining_path_length(new_poses, new_index, current_pose)
    old_peak = path_peak_cost(
        costmap,
        old_poses,
        old_index,
        lookahead_m,
        goal_pose=goal_pose,
        goal_ignore_radius_m=goal_ignore_radius_m,
    )
    new_peak = path_peak_cost(
        costmap,
        new_poses,
        new_index,
        lookahead_m,
        goal_pose=goal_pose,
        goal_ignore_radius_m=goal_ignore_radius_m,
    )
    if (
        old_peak >= high_cost_threshold
        and old_peak - new_peak >= cost_drop_margin
        and new_length <= old_length + 0.60
    ):
        return True, 'lower_obstacle_cost'
    if new_length + improvement_margin_m < old_length and new_peak <= max(
        old_peak + 15, high_cost_threshold - 1
    ):
        return True, 'shorter_path'
    return False, 'hysteresis_kept_current'


class ElderCareNavigationExecutor(Node):
    def __init__(self):
        super().__init__('eldercare_navigation_executor')
        self.execution_clock = PauseClock()
        self.create_subscription(
            String, '/eldercare/competition/status', self.receive_competition_status, 10
        )
        self.declare_parameter('goal_topic', '/eldercare/navigation_executor/goal')
        self.declare_parameter('cancel_topic', '/eldercare/navigation_executor/cancel')
        self.declare_parameter('status_topic', '/eldercare/navigation_executor/status')
        self.declare_parameter('action_name', 'compute_path_to_pose')
        self.declare_parameter('goal_frame', 'map')
        self.declare_parameter('server_wait_timeout', 15.0)
        self.declare_parameter('localization_topic', '/slam/lidar_odom')
        self.declare_parameter('base_odom_topic', '/odom')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel_nav')
        self.declare_parameter('precision_cmd_vel_topic', '/eldercare/navigation/precision_cmd_vel')
        self.declare_parameter('docking_lead_distance', 0.0)
        self.declare_parameter('docking_timeout', 90.0)
        self.declare_parameter('docking_max_forward', 0.20)
        self.declare_parameter('docking_max_lateral', 0.12)
        self.declare_parameter('docking_max_angular', 0.50)
        self.declare_parameter('docking_near_angular_limit', 0.25)
        self.declare_parameter('retreat_max_forward', 0.10)
        self.declare_parameter('retreat_position_tolerance', 0.10)
        self.declare_parameter('retreat_max_angular', 0.20)
        self.declare_parameter('retreat_max_lateral', 0.06)
        self.declare_parameter('retreat_yaw_gain', 1.5)
        self.declare_parameter('retreat_precision_control', False)
        self.declare_parameter('direct_max_forward', 0.08)
        self.declare_parameter('direct_max_lateral', 0.06)
        self.declare_parameter('direct_max_angular', 0.15)
        self.declare_parameter('direct_min_angular', 0.10)
        self.declare_parameter('direct_min_forward', 0.08)
        self.declare_parameter('direct_min_lateral', 0.06)
        self.declare_parameter('direct_separate_axes', False)
        self.declare_parameter('direct_yaw_gain', 1.5)
        self.declare_parameter('transit_use_pose_stop', False)
        self.declare_parameter('transit_align_heading', True)
        self.declare_parameter('transit_continuous_arrival', False)
        self.declare_parameter('transit_capture_distance', 0.08)
        self.declare_parameter('transit_capture_yaw', 0.06)
        self.declare_parameter('transit_arrival_reverse', False)
        self.declare_parameter('target_continuous_arrival', False)
        self.declare_parameter('transit_min_angular', 0.10)
        self.declare_parameter('transit_position_tolerance', 0.20)
        self.declare_parameter('transit_yaw_tolerance', 0.20)
        self.declare_parameter('parking_moving_yaw_tolerance', 0.0)
        self.declare_parameter('parking_yaw_gain_scale', 1.0)
        self.declare_parameter('parking_cross_speed_limit', 0.04)
        self.declare_parameter('gait_min_forward', 0.08)
        self.declare_parameter('gait_min_lateral', 0.06)
        self.declare_parameter('gait_min_angular', 0.10)
        self.declare_parameter('docking_position_tolerance', 0.08)
        self.declare_parameter('docking_yaw_tolerance', 0.10)
        self.declare_parameter('direct_position_tolerance', 0.025)
        self.declare_parameter('direct_yaw_tolerance', 0.05)
        self.declare_parameter('direct_align_before_translation', False)
        self.declare_parameter('direct_precision_control', False)
        self.declare_parameter('target_precision_control', False)
        self.declare_parameter('grasp_adjust_pulse_seconds', 1.5)
        self.declare_parameter('grasp_adjust_min_motion', 0.007)
        self.declare_parameter('grasp_adjust_stop_motion', 0.012)
        self.declare_parameter('grasp_adjust_max_motion', 0.08)
        self.declare_parameter('docking_stable_seconds', 1.50)
        self.declare_parameter('docking_stable_linear_speed', 0.02)
        self.declare_parameter('docking_stable_angular_speed', 0.05)
        self.declare_parameter('require_physical_stop', False)
        self.declare_parameter('path_timeout', 220.0)
        self.declare_parameter('path_lookahead', 0.20)
        self.declare_parameter('path_initial_reverse_distance', 0.0)
        self.declare_parameter('path_max_forward', 0.6)
        self.declare_parameter('path_max_lateral', 0.50)
        self.declare_parameter('path_max_angular', 0.50)
        self.declare_parameter('path_turn_max_angular', 0.0)
        self.declare_parameter('path_tracking_yaw_gain', 1.25)
        self.declare_parameter('path_speed_scale', 1.0)
        self.declare_parameter('path_waypoint_tolerance', 0.10)
        self.declare_parameter('path_docking_distance', 0.10)
        self.declare_parameter('settling_recovery_use_goal_direction', False)
        self.declare_parameter('path_heading_tolerance', 0.5)
        self.declare_parameter('path_replan_enabled', True)
        self.declare_parameter('path_replan_interval_sec', 1.5)
        self.declare_parameter('path_replan_min_remaining_distance', 0.75)
        self.declare_parameter('path_replan_obstacle_lookahead', 1.8)
        self.declare_parameter('path_replan_lethal_cost', 253)
        self.declare_parameter('path_replan_improvement_margin', 0.15)
        self.declare_parameter('path_replan_max_consecutive_failures', 3)
        self.declare_parameter('path_replan_costmap_topic', '/global_costmap/costmap')
        self.declare_parameter('departure_turn_hold', False)
        for name, value in vars(TurnHoldConfig()).items():
            self.declare_parameter('departure_turn_' + name, value)

        def parameter(name):
            return self.get_parameter(name).value

        self.goal_frame = str(parameter('goal_frame'))
        self.server_wait_timeout = float(parameter('server_wait_timeout'))
        self.docking_lead_distance = float(parameter('docking_lead_distance'))
        self.docking_timeout = float(parameter('docking_timeout'))
        self.docking_limits = tuple(
            float(parameter(name))
            for name in ('docking_max_forward', 'docking_max_lateral', 'docking_max_angular')
        )
        self.gait_minimums = tuple(
            float(parameter(name))
            for name in ('gait_min_forward', 'gait_min_lateral', 'gait_min_angular')
        )
        self.docking_tolerances = tuple(
            float(parameter(name))
            for name in ('docking_position_tolerance', 'docking_yaw_tolerance')
        )
        self.direct_tolerances = tuple(
            float(parameter(name)) for name in ('direct_position_tolerance', 'direct_yaw_tolerance')
        )
        self.grasp_adjust_pulse_seconds = float(parameter('grasp_adjust_pulse_seconds'))
        self.grasp_adjust_min_motion = float(parameter('grasp_adjust_min_motion'))
        self.grasp_adjust_stop_motion = float(parameter('grasp_adjust_stop_motion'))
        self.grasp_adjust_max_motion = float(parameter('grasp_adjust_max_motion'))
        self.docking_stable_seconds = float(parameter('docking_stable_seconds'))
        self.docking_stable_linear_speed = float(parameter('docking_stable_linear_speed'))
        self.docking_stable_angular_speed = float(parameter('docking_stable_angular_speed'))
        self.require_physical_stop = bool(parameter('require_physical_stop'))
        self.direct_align_before_translation = bool(parameter('direct_align_before_translation'))
        self.retreat_max_forward = float(parameter('retreat_max_forward'))
        self.retreat_position_tolerance = float(parameter('retreat_position_tolerance'))
        self.retreat_max_angular = float(parameter('retreat_max_angular'))
        self.retreat_max_lateral = float(parameter('retreat_max_lateral'))
        self.retreat_yaw_gain = float(parameter('retreat_yaw_gain'))
        self.retreat_precision_control = bool(parameter('retreat_precision_control'))
        self.parking_moving_yaw_tolerance = float(parameter('parking_moving_yaw_tolerance'))
        self.parking_yaw_gain_scale = float(parameter('parking_yaw_gain_scale'))
        self.parking_cross_speed_limit = float(parameter('parking_cross_speed_limit'))
        self.docking_near_angular_limit = float(parameter('docking_near_angular_limit'))
        self.direct_limits = tuple(
            float(parameter(name))
            for name in ('direct_max_forward', 'direct_max_lateral', 'direct_max_angular')
        )
        self.direct_min_angular = float(parameter('direct_min_angular'))
        self.direct_min_forward = float(parameter('direct_min_forward'))
        self.direct_min_lateral = float(parameter('direct_min_lateral'))
        self.direct_separate_axes = bool(parameter('direct_separate_axes'))
        self.direct_yaw_gain = float(parameter('direct_yaw_gain'))
        self.transit_use_pose_stop = bool(parameter('transit_use_pose_stop'))
        self.transit_align_heading = bool(parameter('transit_align_heading'))
        self.transit_continuous_arrival = bool(parameter('transit_continuous_arrival'))
        self.transit_capture_distance = float(parameter('transit_capture_distance'))
        self.transit_capture_yaw = float(parameter('transit_capture_yaw'))
        self.transit_arrival_reverse = bool(parameter('transit_arrival_reverse'))
        self.target_continuous_arrival = bool(parameter('target_continuous_arrival'))
        self.transit_min_angular = float(parameter('transit_min_angular'))
        self.transit_tolerances = tuple(
            float(parameter(name))
            for name in ('transit_position_tolerance', 'transit_yaw_tolerance')
        )
        self.direct_precision_control = bool(parameter('direct_precision_control'))
        self.target_precision_control = bool(parameter('target_precision_control'))
        self.latest_control = {}
        self.latest_control_at = 0.0
        self.physics_step_rate = None
        self.physics_state_received_at = 0.0
        self.create_subscription(
            String,
            '/eldercare/simulation/state',
            self.receive_simulation_state,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.physical_stop_since = None
        self.physical_stop_episode = None
        self.create_subscription(String, '/x2_sim/control/state', self.receive_control_state, 10)
        self.path_timeout = float(parameter('path_timeout'))
        self.path_lookahead = float(parameter('path_lookahead'))
        self.path_tracking_yaw_gain = float(parameter('path_tracking_yaw_gain'))
        self.path_initial_reverse_distance = float(parameter('path_initial_reverse_distance'))
        path_speed_scale = float(parameter('path_speed_scale'))
        self.path_limits = scaled_path_limits(
            tuple(
                float(parameter(name))
                for name in ('path_max_forward', 'path_max_lateral', 'path_max_angular')
            ),
            path_speed_scale,
        )
        path_turn_max_angular = float(parameter('path_turn_max_angular'))
        if not math.isfinite(path_turn_max_angular) or not 0 <= path_turn_max_angular <= 1.0:
            raise ValueError('path_turn_max_angular must be in [0, 1] (0 uses cruise limit)')
        self.path_turn_max_angular = (
            path_turn_max_angular * path_speed_scale
            if path_turn_max_angular
            else self.path_limits[2]
        )
        self.path_waypoint_tolerance = float(parameter('path_waypoint_tolerance'))
        self.path_docking_distance = float(parameter('path_docking_distance'))
        self.settling_recovery_use_goal_direction = bool(
            parameter('settling_recovery_use_goal_direction')
        )
        self.path_heading_tolerance = float(parameter('path_heading_tolerance'))
        self.path_replan_enabled = bool(parameter('path_replan_enabled'))
        self.path_replan_interval_sec = float(parameter('path_replan_interval_sec'))
        self.path_replan_min_remaining_distance = float(
            parameter('path_replan_min_remaining_distance')
        )
        self.path_replan_obstacle_lookahead = float(parameter('path_replan_obstacle_lookahead'))
        self.path_replan_lethal_cost = int(parameter('path_replan_lethal_cost'))
        self.path_replan_improvement_margin = float(parameter('path_replan_improvement_margin'))
        self.path_replan_max_consecutive_failures = int(
            parameter('path_replan_max_consecutive_failures')
        )
        self.departure_turn_enabled = bool(parameter('departure_turn_hold'))
        self.departure_turn_config = TurnHoldConfig(
            **{name: float(parameter('departure_turn_' + name)) for name in vars(TurnHoldConfig())}
        )
        self.departure_turn = None
        self.departure_turn_used = False
        self.departure_turn_diagnostic = None
        if not self.goal_frame or self.server_wait_timeout <= 0:
            raise ValueError('goal_frame and server_wait_timeout must be valid')
        if (
            self.docking_lead_distance < 0
            or self.docking_timeout <= 0
            or not all(value > 0 for value in self.docking_limits)
            or not 0 < self.retreat_max_forward <= self.docking_limits[0]
            or not 0 < self.retreat_position_tolerance <= 0.15
            or not 0 < self.retreat_max_angular <= self.docking_limits[2]
            or not 0 < self.retreat_max_lateral <= self.docking_limits[1]
            or not 0 < self.retreat_yaw_gain <= 10.0
            or not 0 <= self.parking_moving_yaw_tolerance <= PARKING_HEADING_LIMIT
            or not 0 < self.parking_yaw_gain_scale <= 10.0
            or not 0 < self.parking_cross_speed_limit <= self.docking_limits[1]
            or not 0 < self.docking_near_angular_limit <= self.docking_limits[2]
            or not all(
                0 < direct <= docking
                for direct, docking in zip(self.direct_limits, self.docking_limits)
            )
            or not 0 < self.direct_min_angular <= self.direct_limits[2]
            or not 0 < self.direct_min_forward <= self.direct_limits[0]
            or not 0 < self.direct_min_lateral <= self.direct_limits[1]
            or not 0 < self.direct_yaw_gain <= 10.0
            or not 0 < self.transit_min_angular <= self.docking_limits[2]
            or not all(0 < value <= 0.30 for value in self.transit_tolerances)
            or not 0 < self.transit_capture_distance <= 0.08
            or not 0 < self.transit_capture_yaw <= 0.06
            or not all(
                0 < minimum <= limit
                for minimum, limit in zip(self.gait_minimums, self.docking_limits)
            )
            or not all(value > 0 for value in self.docking_tolerances)
            or not all(value > 0 for value in self.direct_tolerances)
            or not 0 < self.grasp_adjust_pulse_seconds <= 2.0
            or not 0 < self.grasp_adjust_min_motion <= self.grasp_adjust_stop_motion
            or not self.grasp_adjust_stop_motion < self.grasp_adjust_max_motion
            or self.docking_stable_seconds < 0
            or self.docking_stable_linear_speed <= 0
            or self.docking_stable_angular_speed <= 0
            or self.path_timeout <= 0
            or self.path_lookahead <= 0
            or not 0 < self.path_tracking_yaw_gain <= 10.0
            or not 0 <= self.path_initial_reverse_distance <= 2.0
            or self.path_waypoint_tolerance <= 0
            or not 0 < self.path_docking_distance <= 0.40
            or not 0 < self.path_heading_tolerance < math.pi
            or not math.isfinite(self.path_replan_interval_sec)
            or self.path_replan_interval_sec <= 0.0
            or not math.isfinite(self.path_replan_min_remaining_distance)
            or self.path_replan_min_remaining_distance < 0.0
            or not math.isfinite(self.path_replan_obstacle_lookahead)
            or self.path_replan_obstacle_lookahead <= 0.0
            or not 1 <= self.path_replan_lethal_cost <= 254
            or not math.isfinite(self.path_replan_improvement_margin)
            or self.path_replan_improvement_margin < 0.0
            or self.path_replan_max_consecutive_failures < 1
        ):
            raise ValueError('docking parameters must be positive')

        self.status_publisher = self.create_publisher(
            NavigationStatus, str(parameter('status_topic')), 10
        )
        self.command_publisher = self.create_publisher(Twist, str(parameter('cmd_vel_topic')), 10)
        self.precision_command_publisher = self.create_publisher(
            Twist, str(parameter('precision_cmd_vel_topic')), 1
        )
        self.precision_state_publisher = self.create_publisher(
            String, '/eldercare/navigation_executor/precision_state', 100
        )
        self.diagnostic_publisher = self.create_publisher(
            String, '/eldercare/navigation_executor/diagnostics', 100
        )
        self.diagnostic_next_at = 0.0
        self.diagnostic_reason = None
        self.docking_attempts = 0
        self.parking_contracts = {}
        self.parking_region = None
        self.parking_heading_aligned = False
        self.parking_heading_settling = False
        self.parking_heading_started = False
        self.parking_translation_started = False
        self.parking_stop_reason = None
        self.create_subscription(
            String, '/eldercare/navigation_executor/parking_region', self.receive_parking_region, 10
        )
        self.create_timer(
            0.02, self.update_precision, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )
        self.create_subscription(
            NavigationGoal, str(parameter('goal_topic')), self.receive_goal, 10
        )
        self.create_subscription(
            NavigationCancel, str(parameter('cancel_topic')), self.receive_cancel, 10
        )
        if parameter('localization_topic') == parameter('base_odom_topic'):
            raise ValueError('localization_topic and base_odom_topic must differ')
        self.base_odometry_publisher = self.create_publisher(
            Odometry, str(parameter('base_odom_topic')), 10
        )
        self.tf_buffer = ClockAwareBuffer(self, self.receive_clock_jump)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.localization_input = BaseOdometryInput(self.tf_buffer)
        self.create_subscription(
            Odometry,
            str(parameter('localization_topic')),
            self.receive_localized_odometry,
            QoSProfile(depth=8, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.localization_state = {}
        self.localization_received = 0.0
        self.localization_epoch = None
        self.create_subscription(
            String, '/x2_sim/localization/state', self.receive_localization, 10
        )
        self.action_client = ActionClient(self, ComputePathToPose, str(parameter('action_name')))
        self.planner_state_client = self.create_client(GetState, '/planner_server/get_state')
        self.planner_state_future = None
        self.planner_state_requested_at = 0.0
        self.planner_state_checked_at = 0.0
        self.planner_active = False
        self.costmap_clear_client = self.create_client(
            ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap'
        )
        self.planner_recovery_attempted = False
        self.planner_recovery_future = None
        self.latest_global_costmap = None
        self.latest_global_costmap_at = 0.0
        self.create_subscription(
            OccupancyGrid,
            str(parameter('path_replan_costmap_topic')),
            self.receive_global_costmap,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
        )
        self.replan_in_flight = False
        self.replan_request_id = 0
        self.replan_token = 0
        self.replan_handle = None
        self.replan_triggered_by_block = False
        self.replan_started_at = 0.0
        self.last_replan_at = 0.0
        self.next_replan_retry_at = 0.0
        self.consecutive_replan_failures = 0
        self.replan_clear_attempted = False
        self.replan_clear_future = None
        self.replan_diagnostic = None

        self.current_request_id = 0
        self.current_handle = None
        self.pending_goal = None
        self.pending_since = 0.0
        self.next_send_at = 0.0
        self.inflight_goals = {}
        self.accepted_goals = {}
        self.cancel_requested = set()
        self.active_reported = set()
        self.finalized = set()
        self.latest_odometry = None
        self.latest_odometry_at = 0.0
        self.latest_odometry_stamp = None
        self.latest_odometry_stamp_at = 0.0
        self.docking_pose_samples = deque(maxlen=100)
        self.docking_goal = None
        self.active_docking_tolerances = self.docking_tolerances
        self.docking_started_at = 0.0
        self.docking_stable_since = 0.0
        self.docking_captured = False
        self.docking_capture_pose = None
        self.docking_capture_bias = (0.0, 0.0, 0.0)
        self.docking_drive_bias = None
        self.docking_transition_pose = None
        self.docking_transition_motion = None
        self.docking_bias_motion = (0.0, 0.0, 0.0)
        self.docking_calibrations = {}
        self.grasp_adjust_active = False
        self.grasp_adjust_start_pose = None
        self.grasp_adjust_commanded_at = 0.0
        self.grasp_adjust_commanded_stamp = None
        self.grasp_adjust_braking = False
        self.grasp_adjust_pulses = 0
        self.path_poses = []
        self.path_index = 0
        self.path_started_at = 0.0
        self.path_original = None
        self.command_mode = 'stop'
        self.active_docking_mode = None
        self.last_motion_command = (0.0, 0.0, 0.0)
        self.retreat_braking = False
        self.retreat_transition_stable_since = None
        self.create_timer(0.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(
            0.02, self.process_localization, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )

    def receive_goal(self, message):
        error = validate_navigation_goal(message, self.goal_frame)
        if error:
            self.publish_status(message.request_id, NavigationStatus.FAILED, error)
            return

        self.supersede_current(message.request_id)
        self.departure_turn = None
        self.departure_turn_used = False
        self.departure_turn_diagnostic = None
        self.grasp_adjust_active = False
        self.current_request_id = message.request_id
        self.transit_arrival_active = False
        self.transit_arrival_captured = False
        self.arrival_heading_recovery = None
        self.arrival_yaw_tail_rad = 0.0
        candidate = getattr(self, 'parking_contracts', {}).pop(message.request_id, None)
        self.parking_predicted_stop = None
        self.parking_predicted_support = None
        self.parking_selected_tail = None
        self.parking_region = (
            candidate
            if candidate is not None
            and message.mode == NavigationGoal.DIRECT
            and region_matches(
                candidate, message.request_id, getattr(self, 'latest_control', {}), time.monotonic()
            )
            else None
        )
        if candidate is not None and self.parking_region is None:
            self.finish(
                message.request_id, NavigationStatus.FAILED, 'Stale or mismatched parking contract.'
            )
            return
        self.parking_axis = None
        self.parking_start_pose = None
        self.parking_heading_aligned = False
        self.parking_heading_settling = False
        self.parking_heading_started = False
        self.parking_translation_started = False
        self.parking_stop_reason = None
        self.raw_navigation_goal = copy.deepcopy(message.pose.pose)
        self.docking_attempts = 0
        self.active_docking_mode = message.mode
        self.docking_translation_axis = None
        self.current_handle = None
        self.pending_since = self.execution_clock.now()
        self.planner_recovery_attempted = False
        self.planner_recovery_future = None
        ElderCareNavigationExecutor.reset_replan_state(self)
        self.docking_capture_pose = None
        self.docking_drive_bias = None
        self.docking_transition_pose = None
        self.docking_transition_motion = None
        self.docking_calibration_key = docking_calibration_key(
            message, getattr(self, 'require_physical_stop', False)
        )
        self.docking_capture_bias, self.docking_bias_motion = getattr(
            self, 'docking_calibrations', {}
        ).get(self.docking_calibration_key, ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)))
        self.next_send_at = self.pending_since
        self.docking_recovery_active = False
        self.docking_recovery_until = 0.0
        self.docking_recovery_attempts = 0
        self.docking_capture_since = self.pending_since
        if message.mode in (
            NavigationGoal.DIRECT,
            NavigationGoal.RETREAT,
            NavigationGoal.GRASP_ADJUST,
            NavigationGoal.CLEARANCE,
            NavigationGoal.FACE_TABLE,
            NavigationGoal.CENTER_TURN,
        ):
            self.pending_goal = None
            self.docking_goal = message.pose
            # Retreat needs clearance, not the centimetre-level stand-off
            # used to place an object inside the arm workspace.
            self.active_docking_tolerances = (
                (getattr(self, 'retreat_position_tolerance', 0.10), 0.25)
                if message.mode == NavigationGoal.RETREAT
                else self.direct_tolerances
            )
            self.grasp_adjust_active = message.mode == NavigationGoal.GRASP_ADJUST
            self.grasp_adjust_start_pose = None
            self.grasp_adjust_commanded_at = 0.0
            self.grasp_adjust_commanded_stamp = None
            self.grasp_adjust_braking = False
            self.grasp_adjust_pulses = 0
            self.docking_started_at = self.pending_since
            self.docking_stable_since = 0.0
            self.docking_captured = False
            self.bounded_motion_start = None
            self.publish_status(
                message.request_id,
                NavigationStatus.ACCEPTED,
                'Direct ROS odometry motion accepted.',
            )
            self.publish_status(
                message.request_id, NavigationStatus.ACTIVE, 'Direct ROS odometry motion is active.'
            )
            return
        self.pending_goal = message
        self.tick()

    def receive_cancel(self, message):
        request_id = message.request_id
        if request_id == 0 or request_id != self.current_request_id:
            return
        self.cancel_requested.add(request_id)
        ElderCareNavigationExecutor.reset_replan_state(self)
        if self.docking_goal is not None:
            self.publish_command((0.0, 0.0, 0.0))
            self.finish(request_id, NavigationStatus.CANCELED, 'Canceled final docking.')
        elif self.path_poses:
            self.publish_command((0.0, 0.0, 0.0))
            self.finish(
                request_id, NavigationStatus.CANCELED, 'Canceled ROS odometry path following.'
            )
        elif self.pending_goal is not None:
            self.pending_goal = None
            self.finish(request_id, NavigationStatus.CANCELED, 'Canceled the queued Nav2 request.')
        elif self.current_handle is not None:
            self.current_handle.cancel_goal_async()

    def supersede_current(self, replacement_id):
        previous_id = self.current_request_id
        if previous_id == 0 or previous_id == replacement_id:
            return
        self.cancel_requested.add(previous_id)
        ElderCareNavigationExecutor.reset_replan_state(self)
        if self.docking_goal is not None:
            self.publish_command((0.0, 0.0, 0.0))
            self.docking_goal = None
        if self.path_poses:
            self.publish_command((0.0, 0.0, 0.0))
            self.path_poses = []
            self.path_original = None
        if self.current_handle is not None:
            self.current_handle.cancel_goal_async()
        self.publish_status(
            previous_id,
            NavigationStatus.CANCELED,
            f'Navigation request was superseded by {replacement_id}.',
        )
        self.finalized.add(previous_id)

    def tick(self):
        if self.execution_clock.paused:
            self.publish_command((0.0, 0.0, 0.0))
            return
        self.update_path_following()
        self.update_docking()
        if self.pending_goal is None:
            return
        if self.execution_clock.now() - self.pending_since > self.server_wait_timeout:
            request_id = self.pending_goal.request_id
            self.pending_goal = None
            self.finish(
                request_id,
                NavigationStatus.FAILED,
                'Nav2 action server was not ready before the timeout.',
            )
            return
        if self.execution_clock.now() < self.next_send_at:
            return
        if getattr(self, 'planner_recovery_future', None) is not None:
            self.publish_command((0.0, 0.0, 0.0))
            return
        if not self.action_client.server_is_ready():
            return
        if not self.planner_is_ready():
            self.publish_command((0.0, 0.0, 0.0))
            return

        message = self.pending_goal
        self.pending_goal = None
        self.inflight_goals[message.request_id] = message
        goal = ComputePathToPose.Goal()
        goal.goal = (
            staging_pose(message.pose, self.docking_lead_distance)
            if message.mode == NavigationGoal.TARGET
            else message.pose
        )
        goal.use_start = False
        future = self.action_client.send_goal_async(goal)
        future.add_done_callback(
            lambda done, request_id=message.request_id: self.goal_response(request_id, done)
        )

    def planner_is_ready(self):
        """An exposed action endpoint can precede Nav2 plugin activation."""
        now = time.monotonic()
        client, future = self.planner_state_client, self.planner_state_future
        if not client.service_is_ready():
            self.clear_planner_readiness()
            return False
        if future is not None:
            if future.done():
                try:
                    self.planner_active = (
                        future.result().current_state.id == State.PRIMARY_STATE_ACTIVE
                    )
                except Exception as error:
                    self.planner_active = False
                    self.get_logger().warning(
                        f'Planner lifecycle query failed: {error}', throttle_duration_sec=2.0
                    )
                # Age the observation from its request, not when a later goal
                # happens to consume an already-completed reply.
                self.planner_state_checked_at = self.planner_state_requested_at
                self.planner_state_future = None
            elif now - self.planner_state_requested_at >= 2.0:
                client.remove_pending_request(future)
                future.cancel()
                self.planner_state_future = None
                self.planner_active = False
        if self.planner_state_future is None and now - self.planner_state_checked_at >= 0.25:
            self.planner_state_future = client.call_async(GetState.Request())
            self.planner_state_requested_at = now
        return self.planner_active and now - self.planner_state_checked_at < 0.75

    def goal_response(self, request_id, future):
        original = self.inflight_goals.pop(request_id, None)
        try:
            handle = future.result()
        except Exception as error:
            self.finish(
                request_id,
                NavigationStatus.FAILED,
                f'Nav2 goal request raised an exception: {error}',
            )
            return
        if not handle.accepted:
            if request_id in self.cancel_requested:
                self.finish(
                    request_id,
                    NavigationStatus.CANCELED,
                    'Canceled request was not accepted by Nav2.',
                )
                return
            if (
                request_id == self.current_request_id
                and original is not None
                and self.execution_clock.now() - self.pending_since <= self.server_wait_timeout
            ):
                self.pending_goal = original
                self.next_send_at = self.execution_clock.now() + 0.5
                return
            self.finish(request_id, NavigationStatus.FAILED, 'Nav2 rejected the requested pose.')
            return
        if request_id != self.current_request_id:
            handle.cancel_goal_async()
            self.finish(
                request_id,
                NavigationStatus.CANCELED,
                'Nav2 accepted an obsolete request, then canceled it.',
            )
            return

        self.current_handle = handle
        self.accepted_goals[request_id] = original
        self.publish_status(
            request_id, NavigationStatus.ACCEPTED, 'Nav2 accepted the path planning request.'
        )
        self.publish_status(
            request_id, NavigationStatus.ACTIVE, 'Nav2 is planning the requested path.'
        )
        result_future = handle.get_result_async()
        result_future.add_done_callback(
            lambda done, goal_id=request_id: self.goal_result(goal_id, done)
        )
        if request_id in self.cancel_requested:
            handle.cancel_goal_async()

    def goal_result(self, request_id, future):
        original = self.accepted_goals.pop(request_id, None)
        planner_status = None
        try:
            wrapped_result = future.result()
            planner_status = wrapped_result.status
            state, detail = result_state(wrapped_result.status)
        except Exception as error:
            state = NavigationStatus.FAILED
            detail = f'Nav2 result raised an exception: {error}'
        if request_id in self.cancel_requested:
            self.finish(
                request_id, NavigationStatus.CANCELED, 'Nav2 planning terminated after cancel.'
            )
            return
        if (
            state == NavigationStatus.SUCCEEDED
            and request_id == self.current_request_id
            and original is not None
        ):
            poses = list(wrapped_result.result.path.poses)
            if not poses:
                self.finish(request_id, NavigationStatus.FAILED, 'Nav2 returned an empty path.')
                return
            self.current_handle = None
            self.path_poses = poses
            self.departure_turn = None
            self.departure_turn_used = False
            self.departure_turn_diagnostic = None
            self.path_index = 0
            self.path_started_at = self.execution_clock.now()
            self.path_original = original
            ElderCareNavigationExecutor.reset_replan_state(self)
            self.last_replan_at = self.path_started_at
            self.path_reverse_start = None
            distance = getattr(self, 'path_initial_reverse_distance', 0.0)
            odometry = getattr(self, 'latest_odometry', None)
            if original.mode == NavigationGoal.TRANSIT and distance > 0.0 and odometry:
                pose = odometry.pose.pose
                point = next(
                    (
                        p.pose.position
                        for p in poses
                        if math.hypot(
                            p.pose.position.x - pose.position.x,
                            p.pose.position.y - pose.position.y,
                        )
                        >= self.path_lookahead
                    ),
                    poses[-1].pose.position,
                )
                direction = math.atan2(point.y - pose.position.y, point.x - pose.position.x)
                if abs(angle_difference(direction, yaw_from_quaternion(pose.orientation))) > 2.35:
                    self.path_reverse_start = (pose.position.x, pose.position.y)
            self.publish_status(
                request_id,
                NavigationStatus.ACTIVE,
                'Nav2 path ready; ROS odometry path following started.',
            )
            return
        if self.try_planner_recovery(request_id, original, planner_status):
            return
        self.finish(request_id, state, detail)

    def try_planner_recovery(self, request_id, original, planner_status):
        if (
            planner_status != GoalStatus.STATUS_ABORTED
            or original is None
            or request_id != self.current_request_id
            or request_id in self.finalized
            or request_id in self.cancel_requested
            or original.mode not in (NavigationGoal.TARGET, NavigationGoal.TRANSIT)
            or self.planner_recovery_attempted
            or self.execution_clock.now() - self.pending_since > self.server_wait_timeout - 2.0
            or self.latest_odometry is None
            or time.monotonic() - self.latest_odometry_at > 0.75
            or not odometry_is_stable(
                self.latest_odometry,
                self.docking_stable_linear_speed,
                self.docking_stable_angular_speed,
            )
            or not self.costmap_clear_client.service_is_ready()
        ):
            return False
        self.planner_recovery_attempted = True
        self.current_handle = None
        self.publish_command((0.0, 0.0, 0.0))
        self.pending_goal = original
        self.planner_recovery_future = self.costmap_clear_client.call_async(
            ClearEntireCostmap.Request()
        )
        self.planner_recovery_future.add_done_callback(
            lambda done: self.planner_recovery_done(request_id, done)
        )
        self.publish_status(
            request_id,
            NavigationStatus.ACTIVE,
            'Refreshing stale dynamic costmap once before replanning.',
        )
        return True

    def planner_recovery_done(self, request_id, future):
        if (
            request_id != self.current_request_id
            or request_id in self.finalized
            or request_id in self.cancel_requested
            or future is not self.planner_recovery_future
        ):
            return
        self.planner_recovery_future = None
        try:
            if future.result() is None:
                raise RuntimeError('empty costmap refresh response')
        except Exception as error:
            self.finish(request_id, NavigationStatus.FAILED, f'Costmap refresh failed: {error}')
            return
        if self.execution_clock.now() - self.pending_since > self.server_wait_timeout - 2.0:
            self.finish(
                request_id,
                NavigationStatus.FAILED,
                'Costmap refresh exhausted the original planning wait budget.',
            )
            return
        self.next_send_at = self.execution_clock.now() + 2.0

    def receive_global_costmap(self, message):
        self.latest_global_costmap = message
        self.latest_global_costmap_at = time.monotonic()

    def reset_replan_state(self, cancel_handle=True):
        handle = getattr(self, 'replan_handle', None)
        if cancel_handle and handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception:
                pass
        self.replan_token = getattr(self, 'replan_token', 0) + 1
        self.replan_in_flight = False
        self.replan_request_id = 0
        self.replan_handle = None
        self.replan_triggered_by_block = False
        self.replan_started_at = 0.0
        self.next_replan_retry_at = 0.0
        self.consecutive_replan_failures = 0
        self.replan_clear_attempted = False
        self.replan_clear_future = None

    def check_path_blocked_ahead(self, original):
        costmap = getattr(self, 'latest_global_costmap', None)
        if costmap is None or not getattr(self, 'path_poses', None):
            return False, None
        costmap_at = getattr(self, 'latest_global_costmap_at', 0.0)
        if costmap_at > 0.0 and time.monotonic() - costmap_at > 3.0:
            return False, None
        return path_is_blocked_ahead(
            costmap,
            self.path_poses,
            getattr(self, 'path_index', 0),
            getattr(self, 'path_replan_obstacle_lookahead', 1.8),
            getattr(self, 'path_replan_lethal_cost', 253),
            goal_pose=original.pose.pose if original is not None else None,
            goal_ignore_radius_m=0.45,
        )

    def _record_replan_diagnostic(self, phase, **fields):
        self.replan_diagnostic = dict(
            phase=phase,
            execution_time=self.execution_clock.now(),
            request_id=self.current_request_id,
            **fields,
        )

    def _replan_gates_open(self, original):
        if not getattr(self, 'path_replan_enabled', False):
            return False
        if original is None or original.mode not in (NavigationGoal.TARGET, NavigationGoal.TRANSIT):
            return False
        if getattr(self, 'transit_arrival_active', False):
            return False
        if getattr(self, 'departure_turn', None) is not None:
            return False
        if getattr(self, 'parking_region', None) is not None:
            return False
        if getattr(self, 'path_reverse_start', None) is not None:
            return False
        odometry = getattr(self, 'latest_odometry', None)
        if odometry is None or not getattr(self, 'path_poses', None):
            return False
        pose = odometry.pose.pose
        final = original.pose.pose.position
        remaining = math.hypot(final.x - pose.position.x, final.y - pose.position.y)
        if remaining < getattr(self, 'path_replan_min_remaining_distance', 0.75):
            return False
        if (
            getattr(self, 'departure_turn_enabled', False)
            and original.mode == NavigationGoal.TRANSIT
            and not getattr(self, 'departure_turn_used', False)
        ):
            idx = max(0, min(getattr(self, 'path_index', 0), len(self.path_poses) - 1))
            look = getattr(self, 'path_lookahead', 0.20)
            while idx < len(self.path_poses) - 1:
                pt = self.path_poses[idx].pose.position
                if math.hypot(pt.x - pose.position.x, pt.y - pose.position.y) >= look:
                    break
                idx += 1
            target = self.path_poses[idx].pose.position
            dx = target.x - pose.position.x
            dy = target.y - pose.position.y
            if math.hypot(dx, dy) > 1e-6:
                desired_yaw = math.atan2(dy, dx)
                yaw_err = angle_difference(desired_yaw, yaw_from_quaternion(pose.orientation))
                if abs(yaw_err) > getattr(self, 'path_heading_tolerance', 0.5):
                    return False
        return True

    def update_path_replan(self, now, original):
        """Manage periodic and obstacle-blocked async replanning; return True to hold stop."""
        if not ElderCareNavigationExecutor._replan_gates_open(self, original):
            return False

        if (
            getattr(self, 'replan_in_flight', False)
            and now - getattr(self, 'replan_started_at', now) >= 5.0
        ):
            request_id = self.current_request_id
            was_blocked = getattr(self, 'replan_triggered_by_block', False)
            handle = getattr(self, 'replan_handle', None)
            if handle is not None:
                try:
                    handle.cancel_goal_async()
                except Exception:
                    pass
            self.replan_token = getattr(self, 'replan_token', 0) + 1
            self.replan_in_flight = False
            self.replan_handle = None
            ElderCareNavigationExecutor.handle_replan_failure(
                self, request_id, was_blocked, 'Nav2 replan request timed out.'
            )
            if self.current_request_id == 0 or not self.path_poses:
                return True

        if getattr(self, 'replan_clear_future', None) is not None:
            self.publish_command((0.0, 0.0, 0.0))
            return True

        blocked, blocked_dist = ElderCareNavigationExecutor.check_path_blocked_ahead(self, original)
        if blocked:
            self.publish_command((0.0, 0.0, 0.0))
            if not getattr(self, 'replan_in_flight', False) and now >= getattr(
                self, 'next_replan_retry_at', 0.0
            ):
                ElderCareNavigationExecutor.start_path_replan(
                    self, now, original, triggered_by_block=True, blocked_dist=blocked_dist
                )
            return True

        if not getattr(self, 'replan_in_flight', False):
            self.consecutive_replan_failures = 0
            self.replan_clear_attempted = False
            interval = getattr(self, 'path_replan_interval_sec', 1.5)
            last_at = getattr(self, 'last_replan_at', 0.0)
            if now - last_at >= interval:
                ElderCareNavigationExecutor.start_path_replan(
                    self, now, original, triggered_by_block=False, blocked_dist=None
                )
        return False

    def start_path_replan(self, now, original, triggered_by_block, blocked_dist=None):
        client = getattr(self, 'action_client', None)
        if client is None or not client.server_is_ready():
            return False
        request_id = self.current_request_id
        token = getattr(self, 'replan_token', 0) + 1
        self.replan_token = token
        self.replan_in_flight = True
        self.replan_request_id = request_id
        self.replan_handle = None
        self.replan_triggered_by_block = bool(triggered_by_block)
        self.replan_started_at = now
        self.last_replan_at = now

        goal = ComputePathToPose.Goal()
        goal.goal = (
            staging_pose(original.pose, self.docking_lead_distance)
            if original.mode == NavigationGoal.TARGET
            else original.pose
        )
        odometry = getattr(self, 'latest_odometry', None)
        if odometry is not None:
            start = PoseStamped()
            start.header.frame_id = getattr(self, 'goal_frame', 'map')
            start.header.stamp = odometry.header.stamp
            start.pose = copy.deepcopy(odometry.pose.pose)
            goal.start = start
            goal.use_start = True
        else:
            goal.use_start = False

        ElderCareNavigationExecutor._record_replan_diagnostic(
            self,
            'requested',
            trigger='blocked' if triggered_by_block else 'periodic',
            blocked_distance_m=blocked_dist,
        )
        future = client.send_goal_async(goal)
        future.add_done_callback(
            lambda done, rid=request_id, tok=token, blk=bool(triggered_by_block): (
                ElderCareNavigationExecutor.replan_response(self, rid, tok, blk, done)
            )
        )
        return True

    def _replan_callback_is_current(self, request_id, token):
        return (
            token == getattr(self, 'replan_token', 0)
            and request_id == self.current_request_id
            and request_id != 0
            and request_id not in getattr(self, 'cancel_requested', set())
            and request_id not in getattr(self, 'finalized', set())
            and bool(getattr(self, 'path_poses', None))
            and not getattr(self, 'transit_arrival_active', False)
            and getattr(self, 'departure_turn', None) is None
            and getattr(self, 'parking_region', None) is None
        )

    def replan_response(self, request_id, token, triggered_by_block, future):
        try:
            handle = future.result()
        except Exception as error:
            if token == getattr(self, 'replan_token', 0):
                self.replan_in_flight = False
                self.replan_handle = None
            if ElderCareNavigationExecutor._replan_callback_is_current(self, request_id, token):
                ElderCareNavigationExecutor.handle_replan_failure(
                    self, request_id, triggered_by_block, f'Replan request raised: {error}'
                )
            return

        if not ElderCareNavigationExecutor._replan_callback_is_current(self, request_id, token):
            if getattr(handle, 'accepted', False):
                try:
                    handle.cancel_goal_async()
                except Exception:
                    pass
            if token == getattr(self, 'replan_token', 0):
                self.replan_in_flight = False
                self.replan_handle = None
            return

        if not handle.accepted:
            self.replan_in_flight = False
            self.replan_handle = None
            ElderCareNavigationExecutor.handle_replan_failure(
                self, request_id, triggered_by_block, 'Nav2 rejected the replan request.'
            )
            return

        self.replan_handle = handle
        result_future = handle.get_result_async()
        result_future.add_done_callback(
            lambda done, rid=request_id, tok=token, blk=triggered_by_block: (
                ElderCareNavigationExecutor.replan_result(self, rid, tok, blk, done)
            )
        )

    def replan_result(self, request_id, token, triggered_by_block, future):
        if not ElderCareNavigationExecutor._replan_callback_is_current(self, request_id, token):
            if token == getattr(self, 'replan_token', 0):
                self.replan_in_flight = False
                self.replan_handle = None
            return

        self.replan_in_flight = False
        self.replan_handle = None
        try:
            wrapped_result = future.result()
            status = wrapped_result.status
            poses = (
                list(wrapped_result.result.path.poses)
                if status == GoalStatus.STATUS_SUCCEEDED
                else []
            )
        except Exception as error:
            ElderCareNavigationExecutor.handle_replan_failure(
                self, request_id, triggered_by_block, f'Replan result raised: {error}'
            )
            return

        if status != GoalStatus.STATUS_SUCCEEDED or not poses:
            detail = (
                'Nav2 replan returned an empty path.'
                if status == GoalStatus.STATUS_SUCCEEDED
                else f'Nav2 replan finished with status {status}.'
            )
            ElderCareNavigationExecutor.handle_replan_failure(
                self, request_id, triggered_by_block, detail
            )
            return

        original = self.path_original
        odometry = getattr(self, 'latest_odometry', None)
        current_pose = odometry.pose.pose if odometry is not None else None
        currently_blocked, blocked_dist = ElderCareNavigationExecutor.check_path_blocked_ahead(
            self, original
        )
        accept, reason = should_accept_replan(
            currently_blocked,
            self.path_poses,
            self.path_index,
            poses,
            current_pose,
            getattr(self, 'latest_global_costmap', None),
            getattr(self, 'path_replan_obstacle_lookahead', 1.8),
            getattr(self, 'path_replan_improvement_margin', 0.15),
            getattr(self, 'path_replan_lethal_cost', 253),
            goal_pose=original.pose.pose if original is not None else None,
            goal_ignore_radius_m=0.45,
        )
        if accept:
            new_index = nearest_forward_path_index(current_pose, poses)
            self.path_poses = poses
            self.path_index = new_index
            # Keep self.path_started_at and self.departure_turn_used untouched.
            self.consecutive_replan_failures = 0
            self.replan_clear_attempted = False
            self.next_replan_retry_at = 0.0
            ElderCareNavigationExecutor._record_replan_diagnostic(
                self,
                'switched',
                trigger='blocked' if triggered_by_block or currently_blocked else 'periodic',
                reason=reason,
                blocked_distance_m=blocked_dist,
                waypoint_count=len(poses),
                path_index=new_index,
            )
            ElderCareNavigationExecutor.publish_diagnostic(
                self,
                (0.0, 0.0, 0.0),
                getattr(self, 'last_motion_command', (0.0, 0.0, 0.0)),
                f'replan_{reason}',
            )
            return

        if currently_blocked:
            ElderCareNavigationExecutor.handle_replan_failure(
                self,
                request_id,
                True,
                f'Replan candidate rejected while blocked ({reason}).',
            )
            return

        self.consecutive_replan_failures = 0
        ElderCareNavigationExecutor._record_replan_diagnostic(
            self,
            'kept_current',
            trigger='periodic',
            reason=reason,
            waypoint_count=len(poses),
        )

    def handle_replan_failure(self, request_id, triggered_by_block, detail):
        if (
            request_id != self.current_request_id
            or request_id in getattr(self, 'cancel_requested', set())
            or request_id in getattr(self, 'finalized', set())
            or not getattr(self, 'path_poses', None)
        ):
            return
        currently_blocked, blocked_dist = ElderCareNavigationExecutor.check_path_blocked_ahead(
            self, self.path_original
        )
        if not currently_blocked:
            ElderCareNavigationExecutor._record_replan_diagnostic(
                self,
                'ignored_failure',
                trigger='blocked' if triggered_by_block else 'periodic',
                detail=detail,
            )
            return

        self.publish_command((0.0, 0.0, 0.0))
        failures = getattr(self, 'consecutive_replan_failures', 0) + 1
        self.consecutive_replan_failures = failures
        limit = getattr(self, 'path_replan_max_consecutive_failures', 3)
        ElderCareNavigationExecutor._record_replan_diagnostic(
            self,
            'blocked_failure',
            trigger='blocked',
            blocked_distance_m=blocked_dist,
            consecutive_failures=failures,
            detail=detail,
        )
        if failures >= limit:
            self.finish(
                request_id,
                NavigationStatus.FAILED,
                f'Dynamic path replanning failed {failures} consecutive times '
                f'while blocked: {detail}',
            )
            return

        clear_client = getattr(self, 'costmap_clear_client', None)
        if (
            not getattr(self, 'replan_clear_attempted', False)
            and clear_client is not None
            and clear_client.service_is_ready()
        ):
            self.replan_clear_attempted = True
            token = getattr(self, 'replan_token', 0)
            future = clear_client.call_async(ClearEntireCostmap.Request())
            self.replan_clear_future = future
            future.add_done_callback(
                lambda done, rid=request_id, tok=token: (
                    ElderCareNavigationExecutor.replan_clear_done(self, rid, tok, done)
                )
            )
            ElderCareNavigationExecutor.publish_diagnostic(
                self, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 'replan_clearing_costmap'
            )
            return

        self.next_replan_retry_at = self.execution_clock.now() + 0.4

    def replan_clear_done(self, request_id, token, future):
        if future is not getattr(self, 'replan_clear_future', None):
            return
        self.replan_clear_future = None
        if not ElderCareNavigationExecutor._replan_callback_is_current(self, request_id, token):
            return
        try:
            future.result()
        except Exception as error:
            ElderCareNavigationExecutor._record_replan_diagnostic(
                self, 'costmap_clear_failed', detail=str(error)
            )
        # Allow live 10 Hz /unity/obstacles and 5 Hz global_costmap to repopulate before retry.
        self.next_replan_retry_at = self.execution_clock.now() + 0.5

    def receive_localization(self, message):
        try:
            state = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if not isinstance(state, dict):
            return
        epoch = (state.get('session_id'), state.get('generation'))
        if epoch != self.localization_epoch or state.get('state') != 'located':
            self.invalidate_localization()
        elif time.monotonic() - self.localization_received >= 1.0:
            self.clear_localization_feedback()
        if epoch != self.localization_epoch:
            self.tf_buffer.clear()
        self.localization_epoch = epoch
        self.localization_state = state
        self.localization_received = time.monotonic()

    def receive_localized_odometry(self, message):
        state = self.localization_state
        minimum = state.get('located_stamp_sec', 0) * 10**9 + state.get('located_stamp_nanosec', 0)
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        if (
            state.get('state') == 'located'
            and time.monotonic() - self.localization_received < 1.0
            and message.header.frame_id == 'map'
            and message.child_frame_id == 'torso_link'
            and stamp > minimum
        ):
            self.localization_input.enqueue(message)
            self.process_localization()

    def process_localization(self):
        if (
            self.localization_state.get('state') != 'located'
            or time.monotonic() - self.localization_received >= 1.0
        ):
            if self.latest_odometry is not None or self.localization_input.pending:
                self.clear_localization_feedback()
            return
        for output in self.localization_input.drain():
            self.receive_odometry(output)
            self.base_odometry_publisher.publish(output)

    def clear_localization_feedback(self):
        turn = getattr(self, 'departure_turn', None)
        if turn is not None:
            turn.discard_velocity_history()
        self.localization_input.reset()
        self.latest_odometry = None
        self.latest_odometry_stamp = None
        self.latest_odometry_at = 0.0
        self.latest_odometry_stamp_at = 0.0
        self.docking_pose_samples.clear()
        self.docking_stable_since = 0.0
        self.physical_stop_since = None
        if self.current_request_id:
            self.publish_command((0.0, 0.0, 0.0))

    def clear_planner_readiness(self):
        self.planner_active = False
        self.planner_state_checked_at = 0.0
        future = getattr(self, 'planner_state_future', None)
        if future is not None:
            self.planner_state_client.remove_pending_request(future)
            future.cancel()
            self.planner_state_future = None

    def invalidate_localization(self):
        self.clear_localization_feedback()
        self.clear_planner_readiness()
        self.physics_step_rate = None
        self.physics_state_received_at = 0.0
        if self.current_request_id:
            self.finish(
                self.current_request_id, NavigationStatus.FAILED, 'localization invalidated'
            )

    def receive_clock_jump(self):
        self.invalidate_localization()
        # Require a new localization heartbeat after a simulation-clock reset.
        self.localization_received = 0.0

    def receive_odometry(self, message):
        stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
        previous_stamp = getattr(self, 'latest_odometry_stamp', None)
        if not hasattr(self, 'docking_pose_samples'):
            self.docking_pose_samples = deque(maxlen=100)
        if previous_stamp is not None and stamp < previous_stamp:
            self.docking_pose_samples.clear()
        if stamp != getattr(self, 'latest_odometry_stamp', None):
            self.latest_odometry_stamp_at = time.monotonic()
            self.latest_odometry_stamp = stamp
            seconds = stamp[0] + stamp[1] * 1e-9
            self.docking_pose_samples.append((seconds, copy.deepcopy(message.pose.pose)))
            while self.docking_pose_samples and seconds - self.docking_pose_samples[0][0] > 1.0:
                self.docking_pose_samples.popleft()
        self.latest_odometry = message
        self.latest_odometry_at = time.monotonic()
        # At 2x simulation speed the 100 ms planning timer can miss a whole
        # centimetre-scale step. React to fresh feedback during precision
        # motion; the regular timer still enforces timeouts and stale input.
        if self.grasp_adjust_active and not self.execution_clock.paused:
            self.update_docking()

    def update_precision(self):
        # Cut a short pulse between odometry updates. Progress and freshness
        # are still checked against the last measured feedback.
        if self.grasp_adjust_active and not self.execution_clock.paused:
            self.update_docking()

    def update_path_following(self):
        if not self.path_poses or self.current_request_id == 0:
            return
        now = self.execution_clock.now()
        if now - self.path_started_at > self.path_timeout:
            self.publish_command((0.0, 0.0, 0.0))
            self.finish(
                self.current_request_id,
                NavigationStatus.FAILED,
                'ROS odometry path following timed out.',
            )
            return
        if self.latest_odometry is None or time.monotonic() - self.latest_odometry_at > 0.75:
            self.publish_command((0.0, 0.0, 0.0))
            return

        if getattr(self, 'require_physical_stop', False) and (
            not 0 <= time.monotonic() - self.latest_control_at < 0.5
            or self.latest_control.get('state') != 'running'
            or self.latest_control.get('hardware_ready') is not True
        ):
            self.publish_command((0.0, 0.0, 0.0))
            self.docking_stable_since = 0.0
            return

        original = self.path_original
        if (
            original is not None
            and (
                (
                    original.mode == NavigationGoal.TRANSIT
                    and getattr(self, 'transit_continuous_arrival', False)
                )
                or (
                    original.mode == NavigationGoal.TARGET
                    and getattr(self, 'target_continuous_arrival', False)
                )
            )
            and getattr(self, 'require_physical_stop', False)
        ):
            p = self.latest_odometry.pose.pose.position
            final = original.pose.pose.position
            endpoint = self.path_poses[-1].pose.position
            near_endpoint = math.hypot(final.x - endpoint.x, final.y - endpoint.y) <= 0.55
            # Follow the planned route to its last segment. Nav2 may finish
            # within its 0.50 m goal tolerance; continue to the requested grasp
            # or delivery pose without a stop and separate yaw goal.
            remaining = self.path_poses[self.path_index :]
            straight = all(
                abs(
                    (final.x - p.x) * (q.pose.position.y - p.y)
                    - (final.y - p.y) * (q.pose.position.x - p.x)
                )
                <= 0.10 * max(0.10, math.hypot(final.x - p.x, final.y - p.y))
                for q in remaining
            )
            dist_to_final = math.hypot(final.x - p.x, final.y - p.y)
            blocked_before_arrival = (
                not getattr(self, 'transit_arrival_active', False)
                and getattr(self, 'path_replan_enabled', False)
                and dist_to_final >= getattr(self, 'path_replan_min_remaining_distance', 0.75)
                and ElderCareNavigationExecutor.check_path_blocked_ahead(self, original)[0]
            )
            if getattr(self, 'transit_arrival_active', False) or (
                near_endpoint
                and (straight or self.path_index == len(self.path_poses) - 1)
                and dist_to_final <= (0.55 if original.mode == NavigationGoal.TARGET else 1.25)
                and not blocked_before_arrival
            ):
                ElderCareNavigationExecutor.reset_replan_state(self)
                ElderCareNavigationExecutor.update_transit_arrival(self, now, original)
                self.departure_turn = None
                return

        if ElderCareNavigationExecutor.update_path_replan(self, now, original):
            return

        reverse_start = getattr(self, 'path_reverse_start', None)
        if reverse_start is not None:
            p = self.latest_odometry.pose.pose.position
            if math.hypot(p.x - reverse_start[0], p.y - reverse_start[1]) >= (
                self.path_initial_reverse_distance
            ):
                self.path_reverse_start = reverse_start = None
        reverse = reverse_start is not None
        limits = (
            (min(self.path_limits[0], 0.20), min(self.path_limits[1], 0.12), self.path_limits[2])
            if reverse
            else self.path_limits
        )
        turn = getattr(self, 'departure_turn', None)
        values, self.path_index, reached = path_follow_command(
            self.latest_odometry.pose.pose,
            self.path_poses,
            self.path_index,
            self.path_lookahead,
            limits,
            self.path_waypoint_tolerance,
            self.gait_minimums,
            self.path_heading_tolerance,
            (
                getattr(self, 'require_physical_stop', False)
                and self.path_original is not None
                and self.path_original.mode == NavigationGoal.TARGET
            ),
            reverse=reverse,
            turn_max_angular=(
                getattr(self, 'path_turn_max_angular', None)
                if original is not None and original.mode == NavigationGoal.TRANSIT
                else None
            ),
            heading_reference=turn.heading if turn is not None else None,
            tracking_yaw_gain=getattr(self, 'path_tracking_yaw_gain', 1.25),
        )
        if getattr(self, 'departure_turn_enabled', False):
            values = ElderCareNavigationExecutor.update_departure_turn(self, values, reverse)
            if values is None:
                return
        original = self.path_original
        if (
            reached
            and original is not None
            and (
                (
                    original.mode == NavigationGoal.TRANSIT
                    and getattr(self, 'transit_continuous_arrival', False)
                )
                or (
                    original.mode == NavigationGoal.TARGET
                    and getattr(self, 'target_continuous_arrival', False)
                )
            )
            and getattr(self, 'require_physical_stop', False)
        ):
            self.publish_command((0.0, 0.0, 0.0))
            self.finish(
                self.current_request_id,
                NavigationStatus.FAILED,
                'Planned route cannot join continuous arrival; no separate aiming stage.',
            )
            return
        stopping_transit = (
            original is not None
            and original.mode == NavigationGoal.TRANSIT
            and getattr(self, 'require_physical_stop', False)
        )
        if (
            original is not None
            and original.mode in (NavigationGoal.TARGET, NavigationGoal.TRANSIT)
            and getattr(self, 'require_physical_stop', False)
            and self.path_index == len(self.path_poses) - 1
        ):
            position = self.latest_odometry.pose.pose.position
            final = original.pose.pose
            endpoint = self.path_poses[-1].pose.position
            if (
                0.10
                < math.hypot(final.position.x - position.x, final.position.y - position.y)
                <= min(0.40, self.path_lookahead)
                and math.hypot(final.position.x - endpoint.x, final.position.y - endpoint.y)
                <= self.path_waypoint_tolerance
            ):
                control_goal = final
                command_limits = self.docking_limits
                if stopping_transit and (
                    not getattr(self, 'transit_use_pose_stop', False)
                    or not getattr(self, 'transit_align_heading', True)
                ):
                    control_goal = copy.deepcopy(final)
                    control_goal.orientation = copy.deepcopy(
                        self.latest_odometry.pose.pose.orientation
                    )
                    if not getattr(self, 'transit_use_pose_stop', False):
                        command_limits = tuple(
                            min(limit, maximum)
                            for limit, maximum in zip(command_limits, (0.12, 0.08, 0.25))
                        )
                values, _ = docking_command(
                    self.latest_odometry.pose.pose,
                    control_goal,
                    command_limits,
                    self.docking_tolerances,
                    self.gait_minimums,
                    terminal_angular_limit=getattr(self, 'docking_near_angular_limit', 0.25),
                )
        if (
            original is not None
            and (original.mode == NavigationGoal.TARGET or stopping_transit)
            and self.path_index == len(self.path_poses) - 1
            and math.hypot(
                original.pose.pose.position.x - self.latest_odometry.pose.pose.position.x,
                original.pose.pose.position.y - self.latest_odometry.pose.pose.position.y,
            )
            <= (
                getattr(self, 'path_docking_distance', 0.10)
                if getattr(self, 'require_physical_stop', False)
                else 0.20
            )
        ):
            values, reached = (0.0, 0.0, 0.0), True
        self.publish_command(values)
        if not reached:
            return

        original = self.path_original
        request_id = self.current_request_id
        ElderCareNavigationExecutor.reset_replan_state(self)
        self.path_poses = []
        self.path_original = None
        self.publish_command((0.0, 0.0, 0.0))
        if original is not None and (original.mode == NavigationGoal.TARGET or stopping_transit):
            self.retreat_braking = True
            self.retreat_transition_stable_since = None
            if getattr(self, 'require_physical_stop', False):
                self.docking_transition_pose = copy.deepcopy(self.latest_odometry.pose.pose)
                motion = getattr(self, 'last_motion_command', (0.0, 0.0, 0.0))
                heading = yaw_from_quaternion(self.docking_transition_pose.orientation)
                self.docking_transition_motion = (
                    math.cos(heading) * motion[0] - math.sin(heading) * motion[1],
                    math.sin(heading) * motion[0] + math.cos(heading) * motion[1],
                    motion[2],
                )
            self.docking_goal = original.pose
            self.active_docking_tolerances = self.docking_tolerances
            self.docking_started_at = now
            self.docking_stable_since = 0.0
            self.docking_captured = False
            if stopping_transit:
                self.docking_goal = copy.deepcopy(original.pose)
                if getattr(self, 'transit_use_pose_stop', False):
                    self.active_docking_tolerances = getattr(
                        self, 'transit_tolerances', self.docking_tolerances
                    )
                else:
                    self.docking_goal.pose.orientation = copy.deepcopy(
                        self.latest_odometry.pose.pose.orientation
                    )
                    self.active_docking_tolerances = (
                        self.path_waypoint_tolerance,
                        self.direct_tolerances[1],
                    )
                remaining = min(
                    self.docking_timeout, self.path_timeout - (now - self.path_started_at)
                )
                self.docking_started_at = now - (self.docking_timeout - remaining)
                self.docking_capture_bias = (0.0, 0.0, 0.0)
                self.docking_bias_motion = (0.0, 0.0, 0.0)
                self.docking_calibration_key = None
            self.publish_status(
                request_id,
                NavigationStatus.ACTIVE,
                'Nav2 path reached; final ROS odometry docking started.',
            )
            return
        self.finish(
            request_id,
            NavigationStatus.SUCCEEDED,
            'Nav2 path and ROS odometry following succeeded.',
        )

    def update_departure_turn(self, values, reverse):
        original = self.path_original
        if original is None or original.mode != NavigationGoal.TRANSIT or reverse:
            self.departure_turn = None
            return values
        turn = self.departure_turn
        entering = (
            turn is None
            and not self.departure_turn_used
            and abs(values[2]) > 1e-6
            and not any(values[:2])
        )
        if turn is None and not entering:
            return values
        odometry = self.latest_odometry
        p = odometry.pose.pose
        pose = (p.position.x, p.position.y, yaw_from_quaternion(p.orientation))
        stamp = odometry.header.stamp.sec + odometry.header.stamp.nanosec * 1e-9
        control = self.latest_control
        context = (
            self.current_request_id,
            id(self.path_poses),
            self.localization_epoch,
            control.get('session_id'),
            control.get('episode_id'),
        )
        try:
            wall = time.monotonic()
            if (
                wall - self.latest_odometry_at > 0.3
                or wall - self.latest_odometry_stamp_at > 0.3
                or not 0 <= wall - self.latest_control_at < 0.3
                or control.get('state') != 'running'
                or control.get('hardware_ready') is not True
                or not math.isfinite(control.get('root_tilt_deg', math.inf))
                or control.get('root_tilt_deg', math.inf) >= 10.0
            ):
                raise ValueError('Departure turn physical feedback is stale or unsafe')
            if entering:
                point = self.path_poses[self.path_index].pose.position
                heading = math.atan2(point.y - pose[1], point.x - pose[0])
                turn = self.departure_turn = TurnHold(
                    self.departure_turn_config, pose, heading, stamp, context
                )
                self.departure_turn_index = self.path_index
                self.departure_turn_used = True
            correction, error = turn.update(pose, stamp, context, self.path_heading_tolerance)
            self.departure_turn_diagnostic = dict(
                **turn.diagnostic,
                path_index=self.departure_turn_index,
            )
            if turn.phase == 'turn':
                self.path_index = self.departure_turn_index
                angular = gait_command(
                    1.5 * error, self.path_turn_max_angular, self.gait_minimums[2]
                )
                return (*correction, angular)
            # The first release tick may still contain the preceding turn-only
            # command. Continue yaw for that tick; the next tick blends walking
            # using the same heading reference, without a stop or new request.
            result = (
                max(-self.path_limits[0], min(self.path_limits[0], values[0] + correction[0])),
                max(-self.path_limits[1], min(self.path_limits[1], values[1] + correction[1])),
                values[2],
            )
            if turn.phase == 'done':
                self.departure_turn = None
            return result
        except ValueError as error:
            self.departure_turn_diagnostic = {
                **(turn.diagnostic if turn is not None else {}),
                'phase': 'failed',
                'stop_reason': str(error),
                'raw_drift_m': math.dist(pose[:2], turn.anchor) if turn is not None else None,
            }
            self.publish_command((0.0, 0.0, 0.0))
            self.finish(self.current_request_id, NavigationStatus.FAILED, str(error))
            return None

    def update_transit_arrival(self, now, original):
        if not getattr(self, 'transit_arrival_active', False):
            self.transit_arrival_active = True
            self.transit_arrival_started_at = now
            self.transit_arrival_captured = False
            self.arrival_heading_recovery = None
        recovery = getattr(self, 'arrival_heading_recovery', None)
        if now - self.transit_arrival_started_at > 35.0 + (12.0 if recovery else 0.0):
            self.publish_command((0.0, 0.0, 0.0))
            self.finish(
                self.current_request_id,
                NavigationStatus.FAILED,
                'Continuous arrival and bounded heading recovery timed out.',
            )
            return
        pose = self.latest_odometry.pose.pose
        target = getattr(original, 'mode', None) == NavigationGoal.TARGET
        tolerances = self.docking_tolerances if target else self.transit_tolerances
        final = original.pose.pose
        distance = math.hypot(
            pose.position.x - final.position.x, pose.position.y - final.position.y
        )
        self.arrival_yaw_tail_rad = (
            arrival_yaw_tail(getattr(self, 'docking_pose_samples', ())) if distance <= 0.35 else 0.0
        )
        if recovery is not None:
            if not ElderCareNavigationExecutor.update_arrival_heading_recovery(
                self, now, pose, final, tolerances
            ):
                return
        if not self.transit_arrival_captured:
            values, captured = transit_arrival_command(
                pose,
                original.pose.pose,
                tolerances[0],
                0.05 if target else getattr(self, 'transit_capture_distance', 0.08),
                getattr(self, 'transit_capture_yaw', 0.06),
                getattr(self, 'transit_arrival_reverse', False),
                yaw_tail=self.arrival_yaw_tail_rad,
            )
            # Capture immediately when the measured pose is ready. Waiting for
            # a narrow gait phase while replaying the preceding command can
            # walk out of the capture envelope and start another approach.
            self.transit_arrival_captured = captured
            self.publish_command(values)
            return
        self.publish_command((0.0, 0.0, 0.0))
        if not physical_handoff_is_ready(self, now):
            return
        heading_error = angle_difference(
            yaw_from_quaternion(final.orientation), yaw_from_quaternion(pose.orientation)
        )
        if distance > tolerances[0] or abs(heading_error) > tolerances[1]:
            if (
                recovery is None
                and distance <= tolerances[0]
                and tolerances[1] < abs(heading_error) <= 0.35
            ):
                # One stopped, yaw-only correction. Never chase XY or restart
                # the full arrival after recoil. The original arm checks follow.
                self.arrival_heading_recovery = dict(
                    phase='turning',
                    started_at=now,
                    anchor_xy=[pose.position.x, pose.position.y],
                    last_yaw=yaw_from_quaternion(pose.orientation),
                    travel_rad=0.0,
                    initial_error_rad=heading_error,
                )
                self.publish_status(
                    self.current_request_id,
                    NavigationStatus.ACTIVE,
                    f'Arrival heading recoil {heading_error:.4f} rad; one bounded yaw correction.',
                )
                return
            self.finish(
                self.current_request_id,
                NavigationStatus.FAILED,
                'Arrival stopped outside pose tolerance after bounded heading recovery.'
                if recovery is not None
                else 'Arrival stopped outside the bounded heading recovery envelope.',
            )
            return
        self.finish(
            self.current_request_id,
            NavigationStatus.SUCCEEDED,
            'Requested pose reached while walking; single physical stop confirmed.',
        )

    def update_arrival_heading_recovery(self, now, pose, final, tolerances):
        """Turn once within a small measured envelope, then verify a new real stop."""
        recovery = self.arrival_heading_recovery
        yaw = yaw_from_quaternion(pose.orientation)
        recovery['travel_rad'] += abs(angle_difference(yaw, recovery['last_yaw']))
        recovery['last_yaw'] = yaw
        drift = math.dist([pose.position.x, pose.position.y], recovery['anchor_xy'])
        if (
            now - recovery['started_at'] > 12.0
            or drift > 0.12
            or recovery['travel_rad'] > 0.50
            or math.hypot(pose.position.x - final.position.x, pose.position.y - final.position.y)
            > tolerances[0]
        ):
            self.publish_command((0.0, 0.0, 0.0))
            self.finish(
                self.current_request_id,
                NavigationStatus.FAILED,
                'Bounded arrival heading recovery exceeded its time, drift or rotation budget.',
            )
            return False
        if recovery['phase'] == 'stopping':
            return True
        error = angle_difference(yaw_from_quaternion(final.orientation), yaw)
        predicted_error = angle_difference(error, self.arrival_yaw_tail_rad)
        if abs(predicted_error) <= 0.025 and abs(error) <= tolerances[1] * 0.75:
            recovery['phase'] = 'stopping'
            self.publish_command((0.0, 0.0, 0.0))
        else:
            self.publish_command((0.0, 0.0, gait_command(2.0 * predicted_error, 0.30, 0.15)))
        return False

    def update_docking(self):
        if self.docking_goal is None or self.current_request_id == 0:
            return
        now = self.execution_clock.now()
        if now - self.docking_started_at > self.docking_timeout:
            self.publish_command((0.0, 0.0, 0.0))
            self.finish(
                self.current_request_id, NavigationStatus.FAILED, 'Final ROS docking timed out.'
            )
            return
        if self.latest_odometry is None or time.monotonic() - self.latest_odometry_at > 0.75:
            self.publish_command((0.0, 0.0, 0.0))
            return

        if getattr(self, 'require_physical_stop', False) and (
            not 0 <= time.monotonic() - self.latest_control_at < 0.5
            or self.latest_control.get('state') != 'running'
            or self.latest_control.get('hardware_ready') is not True
        ):
            self.publish_command((0.0, 0.0, 0.0))
            self.docking_stable_since = 0.0
            return

        if getattr(self, 'grasp_adjust_active', False):
            if time.monotonic() - self.latest_odometry_stamp_at > 0.75:
                self.publish_command((0.0, 0.0, 0.0))
                self.finish(
                    self.current_request_id,
                    NavigationStatus.FAILED,
                    'Odometry clock stopped advancing during precision motion.',
                )
                return
            self.update_grasp_adjustment(now)
            return

        if getattr(self, 'parking_region', None) is not None:
            self.update_parking_region(now)
            return

        if getattr(self, 'active_docking_mode', None) in (
            NavigationGoal.CLEARANCE,
            NavigationGoal.FACE_TABLE,
            NavigationGoal.CENTER_TURN,
        ):
            self.update_bounded_entry_motion(now)
            return

        if (
            getattr(self, 'require_physical_stop', False)
            and getattr(self, 'active_docking_mode', None) == NavigationGoal.TRANSIT
            and (
                not getattr(self, 'transit_use_pose_stop', False)
                or not getattr(self, 'transit_align_heading', True)
            )
        ):
            self.docking_goal.pose.orientation = copy.deepcopy(
                self.latest_odometry.pose.pose.orientation
            )

        if ElderCareNavigationExecutor.update_docking_transition(self, now):
            return

        # Finish braking before judging the residual pose error. Restarting
        # a gait step during deceleration can keep the robot oscillating at
        # the tolerance boundary indefinitely.
        tolerances = self.active_docking_tolerances
        # A precision stop can recoil outside its final tolerance while still
        # inside the coarse docking envelope. Permit the same bounded settling
        # pulse there; acceptance below continues to use the final tolerance.
        recovery_tolerances = (
            max(tolerances[0], getattr(self, 'docking_position_tolerance', tolerances[0])),
            tolerances[1],
        )
        if ElderCareNavigationExecutor.update_settling_recovery(self, now, recovery_tolerances):
            return
        if (
            self.docking_captured
            and getattr(self, 'require_physical_stop', False)
            and now - getattr(self, 'docking_capture_since', now) >= 2.0
            and gait_motion_is_settled(self.latest_control)
            and odometry_is_stable(
                self.latest_odometry,
                self.docking_stable_linear_speed,
                self.docking_stable_angular_speed,
            )
        ):
            _, within_goal = docking_command(
                self.latest_odometry.pose.pose,
                self.docking_goal.pose,
                self.docking_limits,
                tolerances,
                self.gait_minimums,
            )
            if not within_goal:
                # Recoil can leave the goal while residual body sway prevents
                # the final stand test. Resume navigation after deceleration;
                # accepting the goal still requires the original physical stop.
                self.publish_command((0.0, 0.0, 0.0))
                ElderCareNavigationExecutor.retry_docking_after_recoil(self)
                return
        retreat = getattr(self, 'active_docking_mode', None) == NavigationGoal.RETREAT
        if retreat:

            def command_function(*args):
                return retreat_docking_command(
                    *args,
                    maximums=(
                        getattr(self, 'retreat_max_forward', 0.10),
                        getattr(self, 'retreat_max_lateral', 0.06),
                        getattr(self, 'retreat_max_angular', 0.20),
                    ),
                    yaw_gain=getattr(self, 'retreat_yaw_gain', 1.5),
                )
        else:

            def command_function(*args):
                direct = getattr(self, 'active_docking_mode', None) == NavigationGoal.DIRECT
                minimums = args[4]
                if direct:
                    minimums = (
                        max(minimums[0], getattr(self, 'direct_min_forward', 0.0)),
                        max(minimums[1], getattr(self, 'direct_min_lateral', 0.0)),
                        minimums[2],
                    )
                return docking_command(
                    *args[:4],
                    minimums=minimums,
                    align_before_translation=(
                        getattr(self, 'active_docking_mode', None) == NavigationGoal.DIRECT
                        and getattr(self, 'direct_align_before_translation', False)
                    ),
                    terminal_angular_limit=getattr(self, 'docking_near_angular_limit', 0.25),
                    terminal_lateral_limit=(
                        getattr(self, 'direct_limits', (0.08, 0.08, 0.15))[1] if direct else 0.08
                    ),
                    terminal_forward_limit=(
                        getattr(self, 'direct_limits', (0.12, 0.08, 0.25))[0] if direct else 0.12
                    ),
                    separate_translation_axes=(
                        direct and getattr(self, 'direct_separate_axes', False)
                    ),
                    yaw_gain=getattr(self, 'direct_yaw_gain', 1.5) if direct else 1.5,
                    translation_axis=getattr(self, 'docking_translation_axis', None),
                    rotation_minimum=(
                        getattr(self, 'direct_min_angular', 0.0)
                        if direct
                        else getattr(self, 'transit_min_angular', 0.0)
                        if (
                            getattr(self, 'active_docking_mode', None) == NavigationGoal.TRANSIT
                            and getattr(self, 'transit_use_pose_stop', False)
                        )
                        else 0.0
                    ),
                )

        if not self.docking_captured:
            stationary = getattr(self, 'command_mode', 'stop') == 'stop' and odometry_is_stable(
                self.latest_odometry,
                self.docking_stable_linear_speed,
                self.docking_stable_angular_speed,
            )
            bias_tolerances = tolerances if stationary else (tolerances[0] * 0.5, tolerances[1])
            bias = docking_motion_bias(
                self.latest_odometry.pose.pose,
                self.docking_goal.pose,
                getattr(self, 'docking_capture_bias', (0.0, 0.0, 0.0)),
                bias_tolerances,
                getattr(self, 'docking_bias_motion', (0.0, 0.0, 0.0)),
            )
            if getattr(self, 'require_physical_stop', False) and not retreat:
                if getattr(self, 'docking_drive_bias', None) is None:
                    # Turning and reversing can both recoil forward after the
                    # gait stops. Keep the measured displacement for this capture.
                    if getattr(
                        self, 'active_docking_mode', None
                    ) == NavigationGoal.DIRECT and getattr(self, 'direct_separate_axes', False):
                        # Reuse a measured tail only in its observed approach
                        # direction, including when the approach uses one axis.
                        self.docking_drive_bias = bias
                    else:
                        measured = getattr(self, 'docking_capture_bias', (0.0, 0.0, 0.0))
                        distance = math.hypot(*measured[:2])
                        scale = min(1.0, 0.06 / distance) if distance > 0.0 else 1.0
                        self.docking_drive_bias = (
                            measured[0] * scale,
                            measured[1] * scale,
                            bias[2],
                        )
                bias = self.docking_drive_bias
            coarse_transit = getattr(
                self, 'active_docking_mode', None
            ) == NavigationGoal.TRANSIT and getattr(self, 'transit_use_pose_stop', False)
            direct_single_axis = getattr(
                self, 'active_docking_mode', None
            ) == NavigationGoal.DIRECT and getattr(self, 'direct_separate_axes', False)
            if coarse_transit:
                # This coarse waypoint has room for braking recoil. Chasing a
                # compensated inner goal can otherwise keep stepping around an
                # already valid physical pose instead of ending the waypoint.
                self.docking_drive_bias = bias = (0.0, 0.0, 0.0)
            if (
                getattr(self, 'require_physical_stop', False)
                and getattr(self, 'active_docking_mode', None) == NavigationGoal.TRANSIT
                and not getattr(self, 'transit_use_pose_stop', False)
            ):
                bias = (bias[0], bias[1], 0.0)
            compensated = any(abs(value) > 0.001 for value in bias)
            capture_goal = docking_capture_goal(self.docking_goal.pose, bias)
            raw_tolerances = (tolerances[0] * 0.5, tolerances[1]) if compensated else tolerances
            if (
                (retreat or getattr(self, 'require_physical_stop', False))
                and not stationary
                and not coarse_transit
            ):
                raw_tolerances = (min(raw_tolerances[0], tolerances[0] * 0.5), raw_tolerances[1])
            if getattr(self, 'require_physical_stop', False) and not retreat and stationary:
                _, final_reached = docking_command(
                    self.latest_odometry.pose.pose,
                    self.docking_goal.pose,
                    self.docking_limits,
                    tolerances,
                    self.gait_minimums,
                )
                _, compensated_reached = docking_command(
                    self.latest_odometry.pose.pose,
                    capture_goal,
                    self.docking_limits,
                    raw_tolerances,
                    self.gait_minimums,
                )
                if final_reached or compensated_reached:
                    capture_goal = copy.deepcopy(self.docking_goal.pose)
                    raw_tolerances = tolerances
                    self.docking_drive_bias = (0.0, 0.0, 0.0)
            if direct_single_axis:
                self.docking_translation_axis = docking_translation_axis(
                    self.latest_odometry.pose.pose,
                    capture_goal,
                    tolerances[0],
                    getattr(self, 'docking_translation_axis', None),
                )
            physical_moving_capture = (
                getattr(self, 'require_physical_stop', False) and not stationary and not retreat
            )
            _, raw_reached = command_function(
                self.latest_odometry.pose.pose,
                capture_goal,
                self.docking_limits,
                raw_tolerances,
                self.gait_minimums,
            )
            braking_capture = (
                getattr(self, 'require_physical_stop', False)
                and not retreat
                and not compensated
                and getattr(self, 'command_mode', 'stop') == 'move'
                and measured_braking_capture(
                    getattr(self, 'docking_pose_samples', []),
                    self.latest_odometry.pose.pose,
                    capture_goal,
                    raw_tolerances,
                )
            )
            if (raw_reached or braking_capture) and (
                stationary or retreat or physical_moving_capture
            ):
                values, reached = (0.0, 0.0, 0.0), True
                captured_pose = self.latest_odometry.pose.pose
            else:
                decision_pose, averaged = mean_docking_pose(
                    getattr(self, 'docking_pose_samples', []), self.latest_odometry.pose.pose
                )
                if getattr(self, 'active_docking_mode', None) == NavigationGoal.DIRECT and getattr(
                    self, 'direct_align_before_translation', False
                ):
                    # Near the table, a trailing pose average can keep driving
                    # after the body has crossed the stopping point.
                    decision_pose, averaged = self.latest_odometry.pose.pose, False
                capture_tolerances = (
                    (tolerances[0] * 0.5, raw_tolerances[1])
                    if averaged and not coarse_transit
                    else raw_tolerances
                )
                command_limits = self.docking_limits
                if getattr(self, 'require_physical_stop', False) and not retreat:
                    position = self.latest_odometry.pose.pose.position
                    if (
                        getattr(self, 'active_docking_mode', None) == NavigationGoal.DIRECT
                        or math.hypot(
                            position.x - capture_goal.position.x,
                            position.y - capture_goal.position.y,
                        )
                        <= 0.20
                    ):
                        caps = (
                            getattr(self, 'direct_limits', (0.12, 0.08, 0.25))
                            if getattr(self, 'active_docking_mode', None) == NavigationGoal.DIRECT
                            else (0.12, 0.08, getattr(self, 'docking_near_angular_limit', 0.25))
                        )
                        command_limits = tuple(
                            min(limit, maximum) for limit, maximum in zip(command_limits, caps)
                        )
                if getattr(self, 'active_docking_mode', None) == NavigationGoal.DIRECT and getattr(
                    self, 'direct_precision_control', False
                ):
                    command_limits = tuple(
                        min(limit, maximum)
                        for limit, maximum in zip(
                            command_limits, getattr(self, 'direct_limits', (0.08, 0.06, 0.15))
                        )
                    )
                values, reached = command_function(
                    decision_pose,
                    capture_goal,
                    command_limits,
                    capture_tolerances,
                    self.gait_minimums,
                )
                if (
                    getattr(self, 'require_physical_stop', False)
                    and getattr(self, 'active_docking_mode', None)
                    in (NavigationGoal.DIRECT, NavigationGoal.TARGET)
                    and math.hypot(
                        self.latest_odometry.pose.pose.position.x - capture_goal.position.x,
                        self.latest_odometry.pose.pose.position.y - capture_goal.position.y,
                    )
                    <= 0.20
                ):
                    values = guard_docking_translation(
                        self.latest_odometry.pose.pose, capture_goal, values, tolerances[0]
                    )
                if getattr(self, 'require_physical_stop', False) and not retreat:
                    reached = raw_reached
                captured_pose = self.latest_odometry.pose.pose
            self.publish_command(values)
            if not reached:
                self.docking_stable_since = 0.0
                return
            if retreat:
                # Loaded withdrawal is a route transition. Let the return
                # request start immediately, without standing or a stop dwell.
                self.finish(
                    self.current_request_id,
                    NavigationStatus.SUCCEEDED,
                    'Loaded withdrawal clearance reached; continuing without a physical stop wait.',
                )
                return
            self.docking_captured = True
            self.docking_capture_since = now
            self.docking_capture_pose = copy.deepcopy(captured_pose)
            self.docking_capture_was_moving = not stationary
            motion = getattr(self, 'last_motion_command', (0.0, 0.0, 0.0))
            heading = yaw_from_quaternion(captured_pose.orientation)
            self.docking_capture_motion = (
                math.cos(heading) * motion[0] - math.sin(heading) * motion[1],
                math.sin(heading) * motion[0] + math.cos(heading) * motion[1],
                motion[2],
            )
        else:
            self.publish_command((0.0, 0.0, 0.0))
        if (
            getattr(self, 'active_docking_mode', None) == NavigationGoal.TRANSIT
            and getattr(self, 'transit_use_pose_stop', False)
            and now - self.docking_capture_since >= self.docking_stable_seconds
            and navigation_pose_is_quiet(self)
        ):
            _, reached = docking_command(
                self.latest_odometry.pose.pose,
                self.docking_goal.pose,
                self.docking_limits,
                tolerances,
                self.gait_minimums,
            )
            if reached:
                self.finish(
                    self.current_request_id,
                    NavigationStatus.SUCCEEDED,
                    'Intermediate navigation pose is stable; physical arm handoff remains separate.',
                )
                return
        if not docking_motion_is_stable(self):
            self.docking_stable_since = 0.0
            return
        if self.docking_stable_since == 0.0:
            self.docking_stable_since = now
        if (
            now - self.docking_stable_since < self.docking_stable_seconds
            or not physical_handoff_is_ready(self, now)
        ):
            return
        _, reached = docking_command(
            self.latest_odometry.pose.pose,
            self.docking_goal.pose,
            self.docking_limits,
            tolerances,
            self.gait_minimums,
        )
        if not reached:
            ElderCareNavigationExecutor.retry_docking_after_recoil(self)
            return
        if (
            getattr(self, 'require_physical_stop', False)
            and getattr(self, 'docking_capture_was_moving', False)
            and getattr(self, 'docking_calibration_key', None) is not None
        ):
            self.docking_calibrations[self.docking_calibration_key] = (
                docking_stop_bias(self.docking_capture_pose, self.latest_odometry.pose.pose),
                self.docking_capture_motion,
            )
        self.finish(
            self.current_request_id,
            NavigationStatus.SUCCEEDED,
            'Nav2 staging and final ROS docking both succeeded.',
        )

    def update_bounded_entry_motion(self, now):
        pose = self.latest_odometry.pose.pose
        goal = self.docking_goal.pose
        yaw = yaw_from_quaternion(pose.orientation)
        heading = yaw_from_quaternion(goal.orientation)
        error = angle_difference(heading, yaw)
        just_started = self.bounded_motion_start is None
        if just_started:
            self.bounded_motion_start = copy.deepcopy(pose)
        start = self.bounded_motion_start.position
        face_table = self.active_docking_mode in (
            NavigationGoal.FACE_TABLE,
            NavigationGoal.CENTER_TURN,
        )
        align = self.active_docking_mode != NavigationGoal.CLEARANCE
        if just_started and face_table and abs(error) <= TABLE_FACING_TOLERANCE:
            # A previous navigation stage may already have aligned the body.
            # Verify its real stop instead of starting another small turn.
            self.docking_captured = True
        drift = math.hypot(pose.position.x - start.x, pose.position.y - start.y)
        dx, dy = goal.position.x - pose.position.x, goal.position.y - pose.position.y
        forward = math.cos(heading) * dx + math.sin(heading) * dy
        lateral = -math.sin(heading) * dx + math.cos(heading) * dy
        turn_drift_limit = 0.12 if self.active_docking_mode == NavigationGoal.FACE_TABLE else 0.50
        outside = drift > turn_drift_limit if align else abs(lateral) > 0.30
        if outside or now - self.docking_started_at > 35.0:
            self.publish_command((0.0, 0.0, 0.0))
            self.finish(
                self.current_request_id,
                NavigationStatus.FAILED,
                'Bounded entry motion exceeded its drift/clearance limit.'
                if outside
                else 'Bounded entry motion exceeded its 35 s time budget.',
            )
            return
        large_central_turn = (
            self.active_docking_mode == NavigationGoal.CENTER_TURN
            and self.docking_attempts == 0
            and abs(
                angle_difference(
                    heading, yaw_from_quaternion(self.bounded_motion_start.orientation)
                )
            )
            > 0.20
        )
        capture_angle = 0.04 if face_table else 0.12
        if large_central_turn:
            # Large central turns retain yaw during the physical braking tail.
            # Release earlier, then verify the same strict final heading below.
            capture_angle = 0.12
        reached = abs(error) <= capture_angle if align else forward >= -0.08 and abs(error) <= 0.15
        if not self.docking_captured:
            if reached:
                self.docking_captured = True
            elif align or abs(error) > 0.15:
                angular = math.copysign(
                    0.6
                    if large_central_turn
                    else min(0.3, max(0.15, 1.5 * abs(error)))
                    if face_table
                    else min(0.6, max(0.3, 1.5 * abs(error))),
                    error,
                )
                self.publish_command((0.0, 0.0, angular))
                return
            else:
                # Clear the longitudinal plane without chasing a lateral point.
                # Loaded RETREAT keeps its existing exact goal contract.
                velocity = -min(0.25, max(0.08, 1.2 * abs(forward)))
                self.publish_command((velocity, 0.0, max(-0.15, min(0.15, 1.5 * error))))
                return
        self.publish_command((0.0, 0.0, 0.0))
        if self.active_docking_mode == NavigationGoal.CLEARANCE:
            # Departure is a route transition, not an arm handoff. Release
            # reverse motion at the clearance plane and let the next table
            # goal continue without waiting for standing or a stability dwell.
            self.finish(
                self.current_request_id,
                NavigationStatus.SUCCEEDED,
                'Withdrawal clearance reached; continuing without a physical stop wait.',
            )
            return
        if not docking_motion_is_stable(self):
            self.docking_stable_since = 0.0
            return
        if getattr(self, 'require_physical_stop', False):
            # Control feedback already times a continuous physical stop. Do not
            # start a second identical dwell after that interval has elapsed.
            if not physical_handoff_is_ready(self, now):
                self.docking_stable_since = 0.0
                return
        else:
            if self.docking_stable_since == 0.0:
                self.docking_stable_since = now
            if now - self.docking_stable_since < self.docking_stable_seconds:
                return
        if abs(error) > (TABLE_FACING_TOLERANCE if face_table else 0.20) or (
            not align and forward < -0.10
        ):
            self.docking_attempts += 1
            if self.docking_attempts > 1:
                self.finish(
                    self.current_request_id,
                    NavigationStatus.FAILED,
                    'Bounded entry motion did not retain its stop margin.',
                )
                return
            self.docking_captured = False
            self.docking_stable_since = 0.0
            return
        self.finish(
            self.current_request_id,
            NavigationStatus.SUCCEEDED,
            'Heading aligned without position chasing.',
        )

    def retry_docking_after_recoil(self):
        captured = getattr(self, 'docking_capture_pose', None)
        if captured is not None and (
            not getattr(self, 'require_physical_stop', False)
            or getattr(self, 'active_docking_mode', None) == NavigationGoal.RETREAT
            or getattr(self, 'docking_capture_was_moving', False)
        ):
            self.docking_capture_bias = docking_stop_bias(captured, self.latest_odometry.pose.pose)
            self.docking_bias_motion = getattr(self, 'docking_capture_motion', (0.0, 0.0, 0.0))
            key = getattr(self, 'docking_calibration_key', None)
            if key is not None:
                self.docking_calibrations[key] = (
                    self.docking_capture_bias,
                    self.docking_bias_motion,
                )
            publish_status = getattr(self, 'publish_status', None)
            if publish_status is not None:
                publish_status(
                    self.current_request_id,
                    NavigationStatus.ACTIVE,
                    f'Measured braking offset {self.docking_capture_bias}; retrying final docking.',
                )
        self.docking_captured = False
        self.docking_drive_bias = None
        self.docking_translation_axis = None
        self.docking_stable_since = 0.0
        self.docking_attempts = getattr(self, 'docking_attempts', 0) + 1

    def update_docking_transition(self, now):
        captured = getattr(self, 'docking_transition_pose', None)
        if (
            captured is None
            or not getattr(self, 'require_physical_stop', False)
            or getattr(self, 'active_docking_mode', None)
            not in (NavigationGoal.TARGET, NavigationGoal.TRANSIT)
        ):
            return False
        self.publish_command((0.0, 0.0, 0.0))
        since = getattr(self, 'retreat_transition_stable_since', None)
        if (
            since is None
            or now - since < self.docking_stable_seconds
            or not 0 <= time.monotonic() - self.latest_odometry_at < 0.75
            or not (
                odometry_is_stable(
                    self.latest_odometry,
                    self.docking_stable_linear_speed,
                    self.docking_stable_angular_speed,
                )
                or navigation_pose_is_quiet(self)
            )
            or not 0 <= time.monotonic() - self.latest_control_at < 0.5
            or self.latest_control.get('state') != 'running'
            or self.latest_control.get('hardware_ready') is not True
        ):
            self.docking_stable_since = 0.0
            return True
        if not physical_handoff_is_ready(self, now):
            self.docking_transition_pose = None
            self.retreat_braking = False
            return False
        _, reached = docking_command(
            self.latest_odometry.pose.pose,
            self.docking_goal.pose,
            self.docking_limits,
            self.active_docking_tolerances,
            self.gait_minimums,
        )
        if reached:
            self.docking_drive_bias = (0.0, 0.0, 0.0)
        else:
            if not any(abs(value) > 0.001 for value in self.docking_capture_bias):
                self.docking_capture_bias = docking_stop_bias(
                    captured, self.latest_odometry.pose.pose
                )
                self.docking_bias_motion = getattr(self, 'docking_transition_motion', None) or (
                    0.0,
                    0.0,
                    0.0,
                )
            self.docking_drive_bias = docking_motion_bias(
                self.latest_odometry.pose.pose,
                self.docking_goal.pose,
                self.docking_capture_bias,
                self.active_docking_tolerances,
                getattr(self, 'docking_bias_motion', (0.0, 0.0, 0.0)),
            )
        self.docking_transition_pose = None
        self.retreat_braking = False
        return False

    def update_settling_recovery(self, now, tolerances):
        active = getattr(self, 'docking_recovery_active', False)
        if not getattr(self, 'docking_captured', False) and not active:
            return False
        if not active:
            if (
                now - getattr(self, 'docking_capture_since', now) < 5.0
                or getattr(self, 'docking_recovery_attempts', 0) >= 3
                or self.docking_stable_since != 0.0
                or docking_motion_is_stable(self)
            ):
                return False
        velocity = self.latest_odometry.twist.twist
        previous = getattr(self, 'last_motion_command', (0.0, 0.0, 0.0))
        if getattr(self, 'settling_recovery_use_goal_direction', False) and not getattr(
            self, 'parking_region', None
        ):
            pose, goal = self.latest_odometry.pose.pose, self.docking_goal.pose
            yaw = yaw_from_quaternion(pose.orientation)
            dx, dy = goal.position.x - pose.position.x, goal.position.y - pose.position.y
            previous = (
                math.cos(yaw) * dx + math.sin(yaw) * dy,
                -math.sin(yaw) * dx + math.cos(yaw) * dy,
                0.0,
            )
        values = settling_recovery_command(
            self.latest_odometry.pose.pose,
            self.docking_goal.pose,
            previous,
            self.gait_minimums,
            tolerances,
            0.16,
        )
        modest_sway = (
            math.hypot(velocity.linear.x, velocity.linear.y) < 0.06
            and abs(velocity.angular.z) < 0.10
        )
        if active and (now >= self.docking_recovery_until or values is None or not modest_sway):
            self.publish_command((0.0, 0.0, 0.0))
            self.docking_recovery_active = False
            self.docking_capture_since = now
            self.docking_stable_since = 0.0
            return True
        if values is None or not modest_sway:
            return False
        if not active:
            self.docking_recovery_active = True
            self.docking_recovery_attempts = getattr(self, 'docking_recovery_attempts', 0) + 1
            self.docking_recovery_until = now + 0.16
            self.docking_stable_since = 0.0
            self.publish_status(
                self.current_request_id,
                NavigationStatus.ACTIVE,
                'Persistent docking sway; bounded same-direction settling pulse, then original stop verification.',
            )
        self.publish_command(values)
        return True

    def update_grasp_adjustment(self, now):
        """Accumulate at most two settled pulses, then require measured progress."""
        current = self.latest_odometry.pose.pose
        if self.grasp_adjust_start_pose is None:
            self.grasp_adjust_start_pose = copy.deepcopy(current)
        metrics = precision_progress(self.grasp_adjust_start_pose, current, self.docking_goal.pose)
        displacement = metrics['displacement_m']
        if displacement > self.grasp_adjust_max_motion:
            self.publish_command((0.0, 0.0, 0.0))
            self.finish(
                self.current_request_id,
                NavigationStatus.FAILED,
                f'Grasp adjustment exceeded its motion limit: {displacement:.3f} m.',
            )
            return

        values, reached = docking_command(
            current,
            self.docking_goal.pose,
            self.docking_limits,
            (0.005, self.direct_tolerances[1]),
            self.gait_minimums,
        )
        stamp = self.latest_odometry.header.stamp
        odometry_stamp = stamp.sec + stamp.nanosec * 1e-9
        simulation_now = self.get_clock().now().nanoseconds * 1e-9
        command_stamp = getattr(self, 'grasp_adjust_commanded_stamp', None)
        elapsed = simulation_now - command_stamp if command_stamp is not None else 0.0
        if elapsed < 0:
            self.publish_command((0.0, 0.0, 0.0))
            self.finish(
                self.current_request_id,
                NavigationStatus.FAILED,
                'Simulation clock moved backwards during precision motion.',
            )
            return
        turning = (
            metrics['initial_distance_m'] <= 0.005
            or abs(metrics['initial_yaw_error_rad']) > self.direct_tolerances[1]
        )
        if turning:
            reached = abs(metrics['yaw_error_rad']) <= self.direct_tolerances[1]
            values = (
                0.0,
                0.0,
                0.0
                if reached
                else gait_command(
                    1.5 * metrics['yaw_error_rad'], self.docking_limits[2], self.gait_minimums[2]
                ),
            )
        elif not self.grasp_adjust_braking and not reached:
            # One gait pulse corrects one axis. Recomputing the other axis
            # during body sway requests a whole lateral step for a few mm of
            # error. Stop and relocalize before correcting that residual.
            start = self.grasp_adjust_start_pose
            heading = yaw_from_quaternion(start.orientation)
            dx = self.docking_goal.pose.position.x - start.position.x
            dy = self.docking_goal.pose.position.y - start.position.y
            forward = math.cos(heading) * dx + math.sin(heading) * dy
            lateral = -math.sin(heading) * dx + math.cos(heading) * dy
            values = (
                (gait_command(forward, self.docking_limits[0], self.gait_minimums[0]), 0.0, 0.0)
                if abs(forward) >= abs(lateral)
                else (
                    0.0,
                    gait_command(lateral, self.docking_limits[1], self.gait_minimums[1]),
                    0.0,
                )
            )
        pulse_done = self.grasp_adjust_commanded_at > 0.0 and (
            (not turning and metrics['progress_m'] >= self.grasp_adjust_stop_motion)
            or elapsed >= self.grasp_adjust_pulse_seconds
        )
        self.grasp_adjust_braking = self.grasp_adjust_braking or reached or pulse_done
        publisher = getattr(self, 'precision_state_publisher', None)
        if publisher is not None:
            publisher.publish(
                String(
                    data=json.dumps(
                        {
                            'request_id': self.current_request_id,
                            'stamp_s': simulation_now,
                            'odometry_stamp_s': odometry_stamp,
                            'pulse_count': self.grasp_adjust_pulses,
                            'phase': 'braking' if self.grasp_adjust_braking else 'commanding',
                            'turning': turning,
                            'pulse_elapsed_sim_s': elapsed,
                            'pulse_elapsed_wall_s': now - self.grasp_adjust_commanded_at
                            if self.grasp_adjust_commanded_at
                            else 0.0,
                            **metrics,
                        }
                    )
                )
            )
        if not self.grasp_adjust_braking:
            sent = self.publish_command(values)
            if (
                self.grasp_adjust_commanded_at == 0.0
                and sent is not None
                and any(abs(value) > 1e-6 for value in sent)
            ):
                self.grasp_adjust_commanded_at = now
                self.grasp_adjust_commanded_stamp = simulation_now
                self.grasp_adjust_pulses += 1
            return

        self.publish_command((0.0, 0.0, 0.0))
        progress_ok = (
            metrics['yaw_improvement_rad'] >= 0.005
            if turning
            else metrics['progress_m'] >= self.grasp_adjust_min_motion
            and metrics['goal_error_m'] < metrics['initial_distance_m'] - 0.003
        )
        if not docking_motion_is_stable(self):
            self.docking_stable_since = 0.0
            return
        if self.docking_stable_since == 0.0:
            self.docking_stable_since = now
        if (
            now - self.docking_stable_since >= self.docking_stable_seconds
            and physical_handoff_is_ready(self, now)
        ):
            if (
                not reached
                and not progress_ok
                and not turning
                and self.grasp_adjust_pulses < 2
                and metrics['progress_m'] >= 0.001
                and metrics['goal_error_m'] < metrics['initial_distance_m'] - 0.001
            ):
                # A small but real first half-step can fall below the unchanged
                # 7 mm success gate. Complete one more settled pulse, retaining
                # the original start pose, total 80 mm budget and failure gates.
                self.grasp_adjust_braking = False
                self.grasp_adjust_commanded_at = 0.0
                self.grasp_adjust_commanded_stamp = None
                self.docking_stable_since = 0.0
                return
            if not reached and not progress_ok:
                self.finish(
                    self.current_request_id,
                    NavigationStatus.FAILED,
                    'Grasp adjustment produced no measurable progress toward goal: '
                    f'signed={metrics["progress_m"]:.6f} m, '
                    f'cross={metrics["cross_track_m"]:.6f} m, '
                    f'goal_error={metrics["goal_error_m"]:.6f} m, '
                    f'yaw_improvement={metrics["yaw_improvement_rad"]:.6f} rad.',
                )
                return
            self.finish(
                self.current_request_id,
                NavigationStatus.SUCCEEDED,
                f'Grasp adjustment progressed {metrics["progress_m"]:.6f} m '
                f'(yaw improvement {metrics["yaw_improvement_rad"]:.6f} rad) and '
                'stopped; relocalize before grasping.',
            )

    def publish_command(self, values):
        requested_values = values
        if self.execution_clock.paused:
            values = (0.0, 0.0, 0.0)
        now = self.execution_clock.now()
        requested_mode = self.command_mode_for(values)
        braking_required = (
            retreat_requires_braking
            if getattr(self, 'active_docking_mode', None) == NavigationGoal.RETREAT
            else docking_requires_braking
        )
        previous = getattr(self, 'last_motion_command', (0.0, 0.0, 0.0))
        if (
            (
                getattr(self, 'docking_goal', None) is not None
                or getattr(self, 'active_docking_mode', None) == NavigationGoal.RETREAT
            )
            and self.command_mode == 'move'
            and requested_mode == 'move'
            and braking_required(previous, values)
        ):
            self.retreat_braking = True
            self.retreat_transition_stable_since = None
            self.command_mode = 'stop'
        transition_ready = True
        if getattr(self, 'retreat_braking', False):
            quiet = (
                self.latest_odometry is not None
                and time.monotonic() - self.latest_odometry_at < 0.75
                and (
                    odometry_is_stable(
                        self.latest_odometry,
                        self.docking_stable_linear_speed,
                        self.docking_stable_angular_speed,
                    )
                    or navigation_pose_is_quiet(self)
                )
            )
            if not quiet:
                self.retreat_transition_stable_since = None
            elif self.retreat_transition_stable_since is None:
                self.retreat_transition_stable_since = now
            transition_ready = (
                self.retreat_transition_stable_since is not None
                and now - self.retreat_transition_stable_since >= self.docking_stable_seconds
            )
            if (
                getattr(self, 'docking_recovery_active', False)
                and requested_mode == 'move'
                and not braking_required(
                    getattr(self, 'last_motion_command', (0.0, 0.0, 0.0)), values
                )
            ):
                transition_ready = True
        if requested_mode == 'stop':
            if self.command_mode != 'stop':
                self.command_mode = 'stop'
        elif self.command_mode == 'stop':
            if not transition_ready:
                values = (0.0, 0.0, 0.0)
            else:
                self.command_mode = requested_mode
                self.retreat_braking = False
        if self.command_mode_for(values) == 'move':
            self.last_motion_command = values
        message = Twist()
        message.linear.x, message.linear.y, message.angular.z = values
        precision_publisher = getattr(self, 'precision_command_publisher', None)
        if (
            ElderCareNavigationExecutor.uses_precision_control(self)
            and precision_publisher is not None
        ):
            # Clear the normal path while precision takes the same registered
            # MC source. Its explicit stop avoids Nav2's deceleration tail.
            self.command_publisher.publish(Twist())
            precision_publisher.publish(message)
        else:
            self.command_publisher.publish(message)
        ElderCareNavigationExecutor.publish_diagnostic(self, requested_values, values)
        return values

    def uses_precision_control(self):
        return (
            getattr(self, 'transit_arrival_active', False)
            or getattr(self, 'grasp_adjust_active', False)
            or getattr(self, 'docking_recovery_active', False)
            or getattr(self, 'active_docking_mode', None)
            in (
                NavigationGoal.CLEARANCE,
                NavigationGoal.FACE_TABLE,
                NavigationGoal.CENTER_TURN,
            )
            or (
                getattr(self, 'active_docking_mode', None) == NavigationGoal.DIRECT
                and getattr(self, 'direct_precision_control', False)
            )
            or (
                getattr(self, 'active_docking_mode', None) == NavigationGoal.RETREAT
                and getattr(self, 'retreat_precision_control', False)
            )
            or (
                getattr(self, 'active_docking_mode', None) == NavigationGoal.TARGET
                and getattr(self, 'docking_goal', None) is not None
                and getattr(self, 'target_precision_control', False)
            )
        )

    def receive_parking_region(self, message):
        try:
            region = validate_region(json.loads(message.data))
        except (ValueError, TypeError):
            return
        self.parking_contracts[region['request_id']] = region
        while len(self.parking_contracts) > 8:
            del self.parking_contracts[next(iter(self.parking_contracts))]

    def update_parking_region(self, now):
        region = self.parking_region
        control = self.latest_control
        if (
            control.get('episode_id') != region['episode_id']
            or control.get('session_id') != region['session_id']
        ):
            self.publish_command((0.0, 0.0, 0.0))
            self.finish(
                self.current_request_id, NavigationStatus.FAILED, 'Parking episode changed.'
            )
            return
        if now - self.docking_started_at > region['timeout_seconds']:
            self.publish_command((0.0, 0.0, 0.0))
            self.finish(
                self.current_request_id,
                NavigationStatus.FAILED,
                'Bounded parking budget exhausted.',
            )
            return
        p = self.latest_odometry.pose.pose
        yaw = yaw_from_quaternion(p.orientation)
        pose = (p.position.x, p.position.y, yaw)
        if self.docking_captured:
            if (
                region.get('capture_policy') != 'measured_forward'
                and getattr(self, 'require_physical_stop', False)
                and (
                    ElderCareNavigationExecutor.update_settling_recovery(
                        self,
                        now,
                        (
                            getattr(self, 'docking_position_tolerance', 0.12),
                            region['half_width'][2],
                        ),
                    )
                )
            ):
                return
            self.publish_command((0.0, 0.0, 0.0))
            if (
                not docking_motion_is_stable(self)
                or control.get('owner') != ''
                or not gait_motion_is_settled(control)
            ):
                self.docking_stable_since = 0.0
                return
            if self.docking_stable_since == 0.0:
                self.docking_stable_since = now
            if (
                now - self.docking_stable_since < self.docking_stable_seconds
                or not physical_handoff_is_ready(self, now)
            ):
                return
            if region_contains(region, pose):
                self.finish(
                    self.current_request_id,
                    NavigationStatus.SUCCEEDED,
                    'Stopped inside the prevalidated grasp parking region; fresh visual check required.',
                )
            else:
                self.finish(
                    self.current_request_id,
                    NavigationStatus.FAILED,
                    'Stopped outside the grasp parking region; fresh bounded replan required.',
                )
            return
        if region.get('capture_policy') == 'measured_forward':
            self.update_measured_forward_entry(now, p, pose)
            return
        if (
            not self.parking_translation_started
            and region_contains(region, pose)
            and parking_stand_is_ready(self, now)
        ):
            self.stop_parking_motion(now, p, 'already_inside_region')
            return
        x, y, heading = region['center']
        heading_error = angle_difference(heading, yaw)
        if abs(heading_error) > PARKING_HEADING_LIMIT:
            self.publish_command((0.0, 0.0, 0.0))
            self.finish(
                self.current_request_id,
                NavigationStatus.FAILED,
                'Parking heading escaped the validated approach envelope.',
            )
            return
        try:
            wall_now = time.monotonic()
            if self.physics_step_rate is None or wall_now - self.physics_state_received_at >= 2.5:
                raise ValueError('physical gait rate unavailable')
            if self.physics_step_rate == 0:
                self.publish_command((0.0, 0.0, 0.0))
                return
            support = predicted_support_phase(
                control,
                wall_now - self.latest_control_at,
                steps_per_second=self.physics_step_rate,
            )
        except ValueError as error:
            self.publish_command((0.0, 0.0, 0.0))
            self.finish(
                self.current_request_id,
                NavigationStatus.FAILED,
                f'Fresh calibrated gait phase unavailable: {error}',
            )
            return
        if not self.align_parking_heading(now, yaw):
            return
        moving_yaw_tolerance = max(
            region['half_width'][2], getattr(self, 'parking_moving_yaw_tolerance', 0.0)
        )
        if abs(heading_error) > moving_yaw_tolerance:
            self.stop_parking_motion(now, p, 'measured_heading_left_region')
            return
        dx, dy = x - p.position.x, y - p.position.y
        forward = math.cos(heading) * dx + math.sin(heading) * dy
        lateral = -math.sin(heading) * dx + math.cos(heading) * dy
        if self.parking_axis is None:
            self.parking_axis = 0 if abs(forward) >= abs(lateral) else 1
            self.parking_start_pose = pose
        # Complete one continuous approach, then stop and evaluate. No
        # direction reversals or exact-point retries are permitted here.
        error = (forward, lateral)[self.parking_axis]
        tail = region.get('stop_tail_body', [0.034, -0.039, -0.026])
        predicted_tail = region.get('support_tail_models', {}).get(str(support), tail)
        predictions = predicted_stops(region, pose, support)
        predicted = predictions[0]
        self.parking_predicted_stop = predicted
        self.parking_predicted_support = support
        self.parking_selected_tail = predicted_tail
        support_window = support in region.get('validated_support_phases', [0, 30])
        if (
            all(region_contains(region, stop) for stop in predictions)
            and support_window
            and abs(heading_error) <= region['half_width'][2]
        ):
            self.stop_parking_motion(now, p, 'predicted_region')
            return
        # Aim at the capture position predicted from the measured stop tail.
        capture_forward = forward - (
            math.cos(yaw - heading) * tail[0] - math.sin(yaw - heading) * tail[1]
        )
        capture_lateral = lateral - (
            math.sin(yaw - heading) * tail[0] + math.cos(yaw - heading) * tail[1]
        )
        initial = self.parking_start_pose
        initial_dx, initial_dy = x - initial[0], y - initial[1]
        initial_error = (
            math.cos(heading) * initial_dx + math.sin(heading) * initial_dy,
            -math.sin(heading) * initial_dx + math.cos(heading) * initial_dy,
        )[self.parking_axis]
        expected_speed = (0.08, 0.3)[self.parking_axis]
        if region.get('approach_speed', expected_speed) != expected_speed:
            self.publish_command((0.0, 0.0, 0.0))
            self.finish(
                self.current_request_id,
                NavigationStatus.FAILED,
                'Uncalibrated motion axis for parking region; fresh bounded replan required.',
            )
            return
        if self.parking_axis == 0 and initial_error < 0:
            self.publish_command((0.0, 0.0, 0.0))
            self.finish(
                self.current_request_id,
                NavigationStatus.FAILED,
                'Reverse motion for parking region has no completed calibration.',
            )
            return
        if predicted_tail[self.parking_axis] * initial_error < 0:
            self.publish_command((0.0, 0.0, 0.0))
            self.finish(
                self.current_request_id,
                NavigationStatus.FAILED,
                'Stop tail points against parking region motion; fresh bounded replan required.',
            )
            return
        predicted_axis_error = region_local_error(region, predicted)[self.parking_axis]
        if predicted_axis_error * initial_error >= 0 or error * initial_error < -0.001:
            # Reserve the calibrated tail before the real base passes the
            # center. Waiting for actual overshoot spends that reserve twice.
            self.stop_parking_motion(now, p, 'predicted_stop_reached_center')
            return
        main = math.copysign(
            region.get('approach_speed', (0.08, 0.3)[self.parking_axis]), initial_error
        )
        cross_limit = getattr(self, 'parking_cross_speed_limit', 0.04)
        cross = max(
            -cross_limit,
            min(
                cross_limit, 1.2 * (capture_lateral if self.parking_axis == 0 else capture_forward)
            ),
        )
        calibrated_forward = region.get('approach_forward_speed', 0.0)
        if calibrated_forward and (self.parking_axis != 1 or main <= 0):
            self.publish_command((0.0, 0.0, 0.0))
            self.finish(
                self.current_request_id,
                NavigationStatus.FAILED,
                'Uncalibrated compound approach direction.',
            )
            return
        angular = approach_angular_command(
            region, yaw, getattr(self, 'parking_yaw_gain_scale', 1.0)
        )
        values = (
            (main, cross, angular)
            if self.parking_axis == 0
            else (calibrated_forward, main, angular)
        )
        applied = self.publish_command(values)
        if applied is not None and any(applied[:2]):
            self.parking_translation_started = True

    def update_measured_forward_entry(self, now, physical_pose, pose):
        """One forward pass; actual stopped SDK admission owns the final decision.

        The 8 cm trigger reserves the braking travel observed with this policy
        and reset-arm posture. Actual stopped SDK admission remains mandatory;
        do not restart with lateral-only or reverse pulses near the objects.
        """
        region = self.parking_region
        if getattr(self, 'parking_start_pose', None) is None:
            self.parking_start_pose = pose
        forward, lateral, heading = region_local_error(region, pose)
        travel = math.hypot(
            pose[0] - self.parking_start_pose[0], pose[1] - self.parking_start_pose[1]
        )
        if abs(lateral) > 0.12 or abs(heading) > PARKING_HEADING_LIMIT or travel > 0.90:
            self.stop_parking_motion(now, physical_pose, 'measured_entry_envelope')
        elif forward >= -0.08:
            self.stop_parking_motion(now, physical_pose, 'measured_entry_capture')
        else:
            angular = max(-0.30, min(0.30, -3.0 * heading))
            cross = max(-0.12, min(0.12, -2.5 * lateral))
            applied = self.publish_command((region['approach_speed'], cross, angular))
            if applied is not None and applied[0] > 0:
                self.parking_translation_started = True

    def align_parking_heading(self, now, yaw):
        if self.parking_heading_aligned and self.parking_translation_started:
            return True
        try:
            target, margin = parking_heading_target(self.parking_region)
            angular = parking_heading_command(self.parking_region, yaw, self.gait_minimums[2])
        except ValueError as error:
            self.publish_command((0.0, 0.0, 0.0))
            self.finish(self.current_request_id, NavigationStatus.FAILED, str(error))
            return False
        quiet = parking_stand_is_ready(self, now)
        if self.parking_heading_aligned:
            if quiet and abs(angle_difference(target, yaw)) <= margin:
                return True
            self.parking_heading_aligned = False
            self.parking_heading_settling = True
            self.docking_stable_since = 0.0
            self.publish_command((0.0, 0.0, 0.0))
            return False
        if self.parking_heading_settling:
            self.publish_command((0.0, 0.0, 0.0))
            if not parking_motion_is_quiet(self):
                self.docking_stable_since = 0.0
                return False
            if self.docking_stable_since == 0.0:
                self.docking_stable_since = now
            if not quiet or now - self.docking_stable_since < self.docking_stable_seconds:
                return False
            if abs(angle_difference(target, yaw)) <= margin:
                self.parking_heading_aligned = True
                self.parking_axis = None
                self.docking_stable_since = 0.0
                return True
            self.parking_heading_settling = False
            return False
        if angular == 0.0 and quiet and not self.parking_heading_started:
            self.parking_heading_aligned = True
            self.parking_axis = None
            return True
        if angular == 0.0:
            self.parking_heading_settling = True
            self.docking_stable_since = 0.0
            self.publish_command((0.0, 0.0, 0.0))
        else:
            # Complete rotation before translation. Only models with measured
            # moving heading feedback may mix a bounded angular correction.
            self.parking_heading_started = True
            self.docking_stable_since = 0.0
            self.publish_command((0.0, 0.0, angular))
        return False

    def stop_parking_motion(self, now, pose, reason):
        self.docking_captured = True
        self.docking_capture_since = now
        self.docking_capture_pose = copy.deepcopy(pose)
        self.docking_stable_since = 0.0
        self.parking_stop_reason = reason
        self.publish_command((0.0, 0.0, 0.0))

    def publish_diagnostic(self, requested, actual, reason=None):
        publisher = getattr(self, 'diagnostic_publisher', None)
        if publisher is None:
            return
        now = time.monotonic()
        reason = reason or (
            'central_arrival_stopping'
            if getattr(self, 'transit_arrival_captured', False)
            else 'central_arrival_walking'
            if getattr(self, 'transit_arrival_active', False)
            else 'following_path'
            if getattr(self, 'path_poses', None)
            else 'planning_path'
            if getattr(self, 'pending_goal', None)
            else 'braking'
            if getattr(self, 'retreat_braking', False)
            else 'captured_waiting_for_stop'
            if self.docking_captured
            else 'moving'
            if any(actual)
            else 'waiting'
        )
        if now < self.diagnostic_next_at and reason == self.diagnostic_reason:
            return
        self.diagnostic_next_at = now + 0.1
        self.diagnostic_reason = reason

        def pose_value(pose):
            return (
                None
                if pose is None
                else [pose.position.x, pose.position.y, yaw_from_quaternion(pose.orientation)]
            )

        control = getattr(self, 'latest_control', {})
        measured = None if self.latest_odometry is None else self.latest_odometry.pose.pose
        goal = None if self.docking_goal is None else self.docking_goal.pose
        compensated = (
            None
            if goal is None
            else docking_capture_goal(
                goal, getattr(self, 'docking_drive_bias', None) or (0.0, 0.0, 0.0)
            )
        )
        publisher.publish(
            String(
                data=json.dumps(
                    dict(
                        schema_version=1,
                        wall=now,
                        execution_time=self.execution_clock.now(),
                        session_id=control.get('session_id'),
                        episode_id=control.get('episode_id'),
                        request_id=self.current_request_id,
                        mode=self.active_docking_mode,
                        reason=reason,
                        raw_goal=pose_value(getattr(self, 'raw_navigation_goal', None)),
                        compensated_goal=pose_value(compensated),
                        pose=pose_value(measured),
                        requested_velocity=list(requested),
                        published_velocity=list(actual),
                        odometry_age=now - self.latest_odometry_at,
                        control_age=now - getattr(self, 'latest_control_at', 0.0),
                        physical_control=control,
                        captured=self.docking_captured,
                        stable_since=self.docking_stable_since,
                        capture_bias=self.docking_capture_bias,
                        capture_motion=getattr(self, 'docking_capture_motion', None),
                        parking_region=getattr(self, 'parking_region', None),
                        parking_predicted_stop=getattr(self, 'parking_predicted_stop', None),
                        parking_predicted_support=getattr(self, 'parking_predicted_support', None),
                        parking_selected_tail=getattr(self, 'parking_selected_tail', None),
                        parking_axis=getattr(self, 'parking_axis', None),
                        parking_heading_aligned=getattr(self, 'parking_heading_aligned', False),
                        parking_heading_settling=getattr(self, 'parking_heading_settling', False),
                        parking_translation_started=getattr(
                            self, 'parking_translation_started', False
                        ),
                        parking_stop_reason=getattr(self, 'parking_stop_reason', None),
                        attempts=getattr(self, 'docking_attempts', 0),
                        transit_arrival_active=getattr(self, 'transit_arrival_active', False),
                        transit_arrival_captured=getattr(self, 'transit_arrival_captured', False),
                        arrival_yaw_tail_rad=getattr(self, 'arrival_yaw_tail_rad', 0.0),
                        arrival_heading_recovery=getattr(self, 'arrival_heading_recovery', None),
                        departure_turn=getattr(self, 'departure_turn_diagnostic', None),
                        path_replan=getattr(self, 'replan_diagnostic', None),
                        path_index=getattr(self, 'path_index', None),
                    ),
                    allow_nan=False,
                )
            )
        )

    def receive_control_state(self, message):
        now = time.monotonic()
        try:
            control = json.loads(message.data)
        except (TypeError, json.JSONDecodeError):
            self.physical_stop_since = None
            self.latest_control = {}
            return
        if not isinstance(control, dict):
            self.physical_stop_since = None
            self.latest_control = {}
            return
        episode = (control.get('session_id'), control.get('episode_id'))
        if (
            not physical_control_is_stable(control)
            or type(episode[1]) is not int
            or not isinstance(episode[0], str)
            or not episode[0]
        ):
            self.physical_stop_since = None
        elif (
            episode != self.physical_stop_episode
            or self.physical_stop_since is None
            or not 0 <= now - self.latest_control_at <= 0.5
        ):
            self.physical_stop_since = self.execution_clock.now()
        self.latest_control = control
        self.latest_control_at = now
        self.physical_stop_episode = episode

    def receive_simulation_state(self, message):
        self.physics_step_rate = None
        self.physics_state_received_at = 0.0
        try:
            state = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if not isinstance(state, dict):
            return
        factor, step = state.get('actual_realtime_factor'), state.get('physics_step_s')
        if (
            type(factor) not in (int, float)
            or type(step) not in (int, float)
            or not math.isfinite(factor)
            or not math.isfinite(step)
            or factor < 0
            or step <= 0
        ):
            return
        # Gait phase advances at 100 Hz even when physical contact integration
        # uses substeps. Predict policy ticks rather than physics substeps.
        rate = factor / max(step, 0.01)
        if math.isfinite(rate):
            self.physics_step_rate = rate
            self.physics_state_received_at = time.monotonic()

    def receive_competition_status(self, message):
        try:
            status = json.loads(message.data)
        except (TypeError, json.JSONDecodeError):
            return
        if isinstance(status, dict):
            self.execution_clock.set_paused(status.get('state') == 'paused')
            if self.execution_clock.paused:
                turn = getattr(self, 'departure_turn', None)
                if turn is not None:
                    turn.discard_velocity_history()
                self.publish_command((0.0, 0.0, 0.0))

    @staticmethod
    def command_mode_for(values):
        if any(abs(value) > 1e-6 for value in values):
            return 'move'
        return 'stop'

    def finish(self, request_id, state, detail):
        if request_id in self.finalized:
            return
        if (
            request_id == self.current_request_id
            and ElderCareNavigationExecutor.uses_precision_control(self)
        ):
            self.publish_command((0.0, 0.0, 0.0))
        self.finalized.add(request_id)
        self.publish_status(request_id, state, detail)
        if request_id == self.current_request_id:
            self.current_request_id = 0
            self.current_handle = None
            self.pending_goal = None
            self.planner_recovery_future = None
            ElderCareNavigationExecutor.reset_replan_state(self)
            self.docking_goal = None
            self.docking_drive_bias = None
            self.docking_transition_pose = None
            self.docking_transition_motion = None
            self.grasp_adjust_active = False
            self.docking_recovery_active = False
            self.docking_recovery_until = 0.0
            self.grasp_adjust_start_pose = None
            self.grasp_adjust_commanded_at = 0.0
            self.grasp_adjust_commanded_stamp = None
            self.grasp_adjust_braking = False
            self.path_poses = []
            self.path_original = None
            self.departure_turn = None
            self.transit_arrival_active = False
            self.transit_arrival_captured = False
        self.cancel_requested.discard(request_id)
        self.active_reported.discard(request_id)

    def publish_status(self, request_id, state, detail):
        ElderCareNavigationExecutor.publish_diagnostic(
            self, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), detail
        )
        message = NavigationStatus()
        message.request_id = request_id
        message.state = state
        message.detail = detail
        self.status_publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = ElderCareNavigationExecutor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
