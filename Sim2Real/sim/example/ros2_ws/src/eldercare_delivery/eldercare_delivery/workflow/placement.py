#!/usr/bin/env python3
"""Physical tray placement through the unchanged native IK and command ABI."""

import json
import math
import time
import numpy as np
import pinocchio as pin
from rclpy.time import Time
from x2_arm.config import ARM_POS_ORDER, X2IKConfig
from x2_arm.native_solver import NativeX2ArmIKSolver
from ..safety.stability import wait_for_release_observation
from ..runtime.joint_feedback import JointFeedbackUnavailable


def measured_placement_height(initial_object_z, object_z, tool_z):
    if not all(
        isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
        for value in (initial_object_z, object_z, tool_z)
    ):
        raise ValueError('invalid measured placement height')
    height = initial_object_z - 0.72 + 0.865 + tool_z - object_z
    if not 0.90 < height < 1.0:
        raise ValueError('measured placement height outside existing tool envelope')
    return height


def supported_held_target(metrics):
    return metrics.get('target_held') is True and metrics.get('delivery_supported') is True


def released_stable(metrics):
    return (
        metrics.get('delivery_supported', False)
        and not metrics.get('target_held', True)
        and not metrics.get('target_jaw_contact', True)
        and metrics.get('delivery_actuation_settled', False)
        and metrics.get('delivery_distance_m', math.inf) < 0.10
        and metrics.get('target_speed_mps', math.inf) <= 0.10
        and metrics.get('target_angular_speed_radps', math.inf) <= 0.20
    )


def release_tracking_settled(measured, desired):
    measured = np.asarray(measured)
    desired = np.asarray(desired)
    return (
        measured.shape == (14,)
        and desired.shape == (14,)
        and np.all(np.isfinite(measured))
        and np.all(np.isfinite(desired))
        and np.max(np.abs(measured - desired)) <= 0.06
    )


def measured_withdrawal_settled(node, desired):
    try:
        return release_tracking_settled(node.q(), desired)
    except JointFeedbackUnavailable:
        return False


def fresh_arm_positions(node, description):
    positions = node.wait_for_arm_positions(description)
    return np.asarray([positions[name] for name in ARM_POS_ORDER])


def arm_tracking_settled(measured, desired, tolerance=0.025, right_only=False):
    measured = np.asarray(measured)
    desired = np.asarray(desired)
    if (
        measured.shape != (14,)
        or desired.shape != (14,)
        or not np.all(np.isfinite(measured))
        or not np.all(np.isfinite(desired))
        or not math.isfinite(tolerance)
        or tolerance < 0
    ):
        return False
    error = np.abs(measured - desired)
    return bool(np.max(error[7:] if right_only else error) <= tolerance)


def wait_arm_tracking(node, desired, label, tolerance=0.06, right_only=False):
    stable_since = None

    def settled():
        nonlocal stable_since
        if not node.healthy():
            return True
        now = time.monotonic()
        try:
            valid = arm_tracking_settled(node.q(), desired, tolerance, right_only)
        except JointFeedbackUnavailable:
            valid = False
        if not valid:
            stable_since = None
        elif stable_since is None:
            stable_since = now
        return stable_since is not None and now - stable_since >= 0.25

    node.wait(settled, label, 5.0)
    if not node.healthy():
        raise RuntimeError('Unity failed during ' + label)


def planned_motion_seconds(start, trajectory, minimum=1.5):
    previous = np.asarray(start, dtype=float)
    maximum_step = 0.0
    segments = 0
    if previous.shape != (14,) or not np.all(np.isfinite(previous)):
        raise ValueError('invalid placement joint trajectory')
    for desired in trajectory:
        desired = np.asarray(desired, dtype=float)
        if (
            previous.shape != (14,)
            or desired.shape != (14,)
            or not np.all(np.isfinite(previous))
            or not np.all(np.isfinite(desired))
        ):
            raise ValueError('invalid placement joint trajectory')
        maximum_step = max(maximum_step, float(np.max(np.abs(desired - previous))))
        segments += 1
        previous = desired
    return max(minimum, 3.75 * segments * maximum_step)


def transform(node, parent, child):
    node.wait(lambda: node.tf.can_transform(parent, child, Time()), 'measured TF')
    t = node.tf.lookup_transform(parent, child, Time()).transform
    p, q = t.translation, t.rotation
    return pin.SE3(pin.Quaternion(q.w, q.x, q.y, q.z).matrix(), np.array([p.x, p.y, p.z]))


def prepare_carry(node):
    """Retain the same initial joint posture that the SDK restores after grasp."""
    from .claw_hold import require_claw_hold, wait_for_claw_hold
    from .delivery import INITIAL

    node.wait(lambda: node.latest['control'].get('standing'), 'standing for carry', 15)
    wait_for_claw_hold(node)
    measured = fresh_arm_positions(node, 'fresh AimDK arm feedback before carry')
    desired = np.asarray(INITIAL)
    duration = planned_motion_seconds(measured, [desired])
    node.command.execute_arm(
        measured,
        desired,
        duration,
        (0.0, 0.1),
        cancel_requested=lambda: not node.healthy(),
    )
    wait_arm_tracking(node, desired, 'initial carry posture tracking')
    require_claw_hold(node)
    if not node.latest['competition']['judge_metrics']['target_held']:
        raise RuntimeError('carry hold lost')
    node.last_arm_command = desired.tolist()


def monotonic_release_openings(measured_opening):
    """Open from Unity's measured mean aperture without reconstructing jaw geometry."""
    if (
        isinstance(measured_opening, bool)
        or not isinstance(measured_opening, (int, float))
        or not math.isfinite(measured_opening)
        or not 0.0 <= measured_opening <= 1.0
    ):
        raise ValueError('invalid measured hand opening')
    # Unity publishes the mean of two nonnegative, normalized jaw openings.
    # Their sum bounds either side, including an asymmetric loaded grip.
    start = min(1.0, 2.0 * measured_opening + 0.02)
    return tuple(float(value) for value in np.linspace(start, 1.0, 4))


def detached_supported_target(metrics):
    if (
        metrics.get('target_held') is not False
        or metrics.get('target_jaw_contact') is not False
        or metrics.get('delivery_supported') is not True
    ):
        return False
    for key, limit in (('target_speed_mps', 0.10), ('target_angular_speed_radps', 0.20)):
        value = metrics.get(key)
        if (
            not isinstance(value, (float, int))
            or isinstance(value, bool)
            or not math.isfinite(value)
            or not 0.0 <= value <= limit
        ):
            return False
    return True


def place(node):
    node.phase('releasing')
    node.wait(lambda: node.latest['control'].get('standing'), 'stopped for placement', 15)
    if not node.latest['competition']['judge_metrics']['target_held']:
        raise RuntimeError('no held object')
    node.mode('UPPERBODY_REMOTE_SPLIT')
    solver = NativeX2ArmIKSolver(X2IKConfig.default_omnipicker())
    q = fresh_arm_positions(node, 'fresh AimDK arm feedback before placement')
    xyz = np.array(solver.fk_xyz('right', q))
    rpy = solver.fk_rpy('right', q)
    base_from_map = transform(node, 'base_link', 'map')
    # The side-standing medicine box needs extra support clearance before opening.
    target_index = node.latest['competition']['target_index']
    clearance = {2: 0.075, 0: 0.075}.get(target_index, 0.065)
    if target_index == 3:
        node.wait(
            lambda: time.monotonic() - node.received.get('targets', 0.0) < 0.5,
            'fresh held object height',
            5,
        )
        targets = node.latest['targets']
        if targets.header.frame_id != 'map' or len(targets.poses) <= 3:
            raise RuntimeError('held object pose is not in map')
        measured_tool = transform(node, 'map', 'x2_measured/R_omnipicker_base_link')
        clearance = (
            measured_placement_height(
                node.initial_target_height_m,
                targets.poses[3].position.z,
                float(measured_tool.translation[2]),
            )
            - 0.871
        )
        print('MEASURED_PLACEMENT_CLEARANCE', clearance, flush=True)
    # The tall milk bottle is held leaning toward the wrist. Correct this
    # fixed grasp-to-object angle before lowering it onto its small base.
    placement_rpy = [
        -1.2563205487037763,
        -math.pi / 2 + (math.radians(0) if target_index == 3 else 0.07),
        -1.8852721048860168,
    ]
    tool_map_x = 0.730 if target_index == 3 else 0.735
    goal = base_from_map * np.array([tool_map_x, 1.75, 0.865 + clearance])
    high = max(float(xyz[2]), float(goal[2]) + (0.09 if target_index == 3 else 0.06))
    transit_rpy = placement_rpy
    raised = [0.25, -0.28 if target_index == 3 else -0.23, high]
    steps = [('raise', raised, transit_rpy)]
    steps.append(('over_tray', [goal[0], goal[1], high], placement_rpy))
    steps.append(('lower', goal, placement_rpy))
    plans = []
    previous_xyz = xyz.copy()
    previous_rpy = np.asarray(rpy)
    for index, (label, p, r) in enumerate(steps):
        count = (
            1
            if index == 0
            else max(1, int(math.ceil(np.linalg.norm(np.asarray(p) - previous_xyz) / 0.015)))
        )
        if label == 'upright':
            count = max(
                count, math.ceil(np.linalg.norm(np.asarray(r) - previous_rpy) / math.radians(2))
            )
        trajectory = []
        for fraction in np.linspace(1 / count, 1, count):
            point = previous_xyz + (np.asarray(p) - previous_xyz) * fraction
            orientation = (
                previous_rpy + (np.asarray(r) - previous_rpy) * fraction
                if label == 'upright'
                else r
            )
            result = solver.solve_6d('right', [*point, *orientation], q)
            if not result.success:
                raise RuntimeError(label + ' IK failed: ' + str(result))
            q = list(result.arm_pos)
            trajectory.append(q)
        plans.append((label, trajectory))
        previous_xyz = np.array(p)
        previous_rpy = np.asarray(r)
    print('PLACEMENT_PLAN', json.dumps([(x, list(p), r) for x, p, r in steps]), flush=True)
    last_desired = fresh_arm_positions(node, 'fresh AimDK arm feedback after placement planning')
    last_command = np.asarray(getattr(node, 'last_arm_command', last_desired)).copy()

    def send(desired, duration):
        nonlocal last_command, last_desired
        command = np.array(solver.clip_arm_pos(np.asarray(desired)))
        node.command.execute_arm(
            last_command, command, duration, (0.0, 0.1), cancel_requested=lambda: not node.healthy()
        )
        last_command = command
        last_desired = np.array(desired)
        if not node.latest['competition']['judge_metrics']['target_held']:
            raise RuntimeError('physical hold lost')

    for label, trajectory in plans:
        print('PLACE', label, flush=True)
        command_trajectory = [
            np.asarray(solver.clip_arm_pos(np.asarray(desired))) for desired in trajectory
        ]
        duration = planned_motion_seconds(last_command, command_trajectory)
        for desired in trajectory:
            send(desired, duration / len(trajectory))
        wait_arm_tracking(
            node, last_desired, 'placement position tracking ' + label, right_only=True
        )
        print('TRACKING', label, (last_desired - np.asarray(node.q()))[7:].tolist(), flush=True)
    tool = transform(node, 'map', 'x2_measured/R_omnipicker_base_link')
    print('MEASURED_TOOL', tool, 'JUDGE', node.latest['competition'], flush=True)
    # Keep the entire gripper above the support until the object is released.
    if (
        np.linalg.norm(tool.translation[:2] - np.array([tool_map_x, 1.75])) > 0.035
        or not 0.90 < tool.translation[2] < 1.0
    ):
        raise RuntimeError('measured tool outside placement tolerance')
    if target_index == 3:
        stable_since = None

        def seated():
            nonlocal stable_since
            if not node.healthy():
                return True
            now = time.monotonic()
            valid = now - node.received.get('competition', 0.0) < 0.5 and supported_held_target(
                node.latest['competition']['judge_metrics']
            )
            if not valid:
                stable_since = None
            elif stable_since is None:
                stable_since = now
            return stable_since is not None and now - stable_since >= 0.25

        node.wait(seated, 'supported milk before opening', 5.0)
        if not node.healthy():
            raise RuntimeError('Unity failed before milk release')
    withdrawal = []
    release_start = np.array([tool_map_x, 1.75, 0.865 + clearance])
    # Clear the wide fingertip diagonally before a full opening sweep.
    # Only the box's final lift permits free orientation.
    release_waypoints = (
        [release_start + np.array([-0.06, 0.0, 0.06]), release_start + np.array([-0.10, 0.0, 0.08])]
        if target_index == 3
        else (
            [
                release_start + np.array([-0.06, 0.0, 0.08]),
                release_start + np.array([-0.06, 0.0, 0.14]),
            ]
            if target_index == 2
            else (
                [
                    release_start + np.array([0.0, 0.0, 0.06]),
                    release_start + np.array([-0.060, 0.0, 0.08]),
                ]
                if target_index == 1
                else [
                    release_start + np.array([-0.045, 0.0, 0.0]),
                    release_start + np.array([-0.060, 0.0, 0.04]),
                ]
            )
        )
    )
    box_lift_samples = 0
    milk_lift_samples = 0
    previous_release = release_start
    release_joints = last_desired
    for endpoint in release_waypoints:
        count = max(1, math.ceil(np.linalg.norm(endpoint - previous_release) / 0.01))
        if target_index == 2 and endpoint is release_waypoints[-1]:
            box_lift_samples = count
        if target_index == 3 and endpoint is release_waypoints[-1]:
            milk_lift_samples = count
        for fraction in np.linspace(1 / count, 1, count):
            release_goal = base_from_map * (
                previous_release + (endpoint - previous_release) * fraction
            )
            release = (
                solver.solve_position('right', release_goal.tolist(), release_joints)
                if target_index == 2 and endpoint is release_waypoints[-1]
                else solver.solve_6d('right', [*release_goal, *placement_rpy], release_joints)
            )
            if not release.success:
                raise RuntimeError('release retreat IK failed: ' + str(release))
            release_joints = np.asarray(release.arm_pos)
            withdrawal.append(np.array(solver.clip_arm_pos(release_joints)))
        previous_release = endpoint
    final_opening = 1.0 if target_index in (1, 2, 3) else 0.55
    opening_seconds = (0.4, 0.4, 0.6, 1.0)
    opening_stages = tuple(zip((0.25, 0.35, 0.40, final_opening), opening_seconds))
    if target_index in (1, 2, 3):
        measured = node.wait_for_hand_openings('fresh Unity hand opening')[1]
        opening_stages = tuple(zip(monotonic_release_openings(measured), opening_seconds))
        if target_index == 2:
            final_opening = max(0.45, opening_stages[0][0])
            opening_stages = ((final_opening, 0.8),)
        elif target_index == 3:
            final_opening = opening_stages[0][0]
            opening_stages = ((final_opening, 0.8),)
        print(
            'MEASURED_RELEASE_OPENINGS',
            json.dumps(dict(hand_opening=measured, stages=opening_stages)),
            flush=True,
        )
    for opening, duration in opening_stages:
        print('RELEASE_OPENING', opening, flush=True)
        node.command.execute_arm(
            last_command,
            last_command,
            duration,
            (0.0, opening),
            cancel_requested=lambda: not node.healthy(),
        )
    withdrawal_seconds = planned_motion_seconds(last_command, withdrawal, 3.0)
    withdrawal_remaining = len(withdrawal)
    for command in withdrawal:
        withdrawal_remaining -= 1
        # Keep the seated target at its release opening until the
        # fingers clear the support and object before the full opening sweep.
        opening = final_opening if target_index in (1, 2, 3) and withdrawal_remaining else 1.0
        if (target_index == 2 and withdrawal_remaining == box_lift_samples - 1) or (
            target_index == 3 and withdrawal_remaining == milk_lift_samples - 1
        ):
            stable_since = None

            def detached():
                nonlocal stable_since
                if not node.healthy():
                    return True
                now = time.monotonic()
                valid = now - node.received.get(
                    'competition', 0.0
                ) < 0.5 and detached_supported_target(node.latest['competition']['judge_metrics'])
                if not valid:
                    stable_since = None
                elif stable_since is None:
                    stable_since = now
                return stable_since is not None and now - stable_since >= 0.25

            label = (
                'supported milk detached before full opening'
                if target_index == 3
                else 'supported box detached before free-orientation lift'
            )
            node.wait(detached, label, 3.0)
            if not node.healthy():
                raise RuntimeError('Unity failed before ' + label)
        node.command.execute_arm(
            last_command,
            command,
            withdrawal_seconds / len(withdrawal),
            (0.0, opening),
            cancel_requested=lambda: not node.healthy(),
        )
        last_command = command
    node.wait(
        lambda: measured_withdrawal_settled(node, release_joints),
        'measured withdrawal tracking',
        5.0,
    )
    print(
        'RELEASE_WITHDRAWN',
        transform(node, 'map', 'x2_measured/R_omnipicker_base_link'),
        flush=True,
    )
    node.phase('judging')
    node.mode('STAND_DEFAULT')
    node.release_observation = wait_for_release_observation(node)
    # Unity ends its measured delivery independently; keep the algorithm result local.
    node.phase('finished')
