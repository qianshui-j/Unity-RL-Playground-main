import copy
import math
import json
from pathlib import Path
from types import SimpleNamespace

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from eldercare_delivery.msg import NavigationGoal, NavigationStatus
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from unittest.mock import Mock


from eldercare_delivery.navigation import executor as MODULE

SCRIPT = Path(MODULE.__file__)


def bounded_entry_node(mode):
    odometry = Odometry()
    odometry.pose.pose.orientation.w = 1.0
    goal = copy.deepcopy(odometry.pose)
    commands, finished = [], []
    return (
        SimpleNamespace(
            latest_odometry=odometry,
            docking_goal=goal,
            active_docking_mode=mode,
            bounded_motion_start=None,
            docking_started_at=0.0,
            docking_captured=False,
            docking_stable_since=0.0,
            docking_stable_seconds=1.0,
            docking_attempts=0,
            current_request_id=7,
            publish_command=commands.append,
            finish=lambda *a: finished.append(a),
        ),
        commands,
        finished,
    )


@pytest.mark.parametrize(
    'mode',
    [
        NavigationGoal.FACE_TABLE,
        NavigationGoal.CENTER_TURN,
    ],
)
def test_bounded_stop_uses_one_continuous_physical_dwell(monkeypatch, mode):
    node, commands, finished = bounded_entry_node(mode)
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    node.require_physical_stop = True
    node.docking_stable_linear_speed = 0.02
    node.docking_stable_angular_speed = 0.05
    node.latest_control_at = 100.0
    node.latest_control = dict(
        standing=True,
        hardware_ready=True,
        state='running',
        root_speed_mps=0.0,
        root_angular_speed_radps=0.0,
    )
    node.physical_stop_since = None
    MODULE.ElderCareNavigationExecutor.update_bounded_entry_motion(node, 5.0)
    assert not finished
    node.physical_stop_since = 4.5
    MODULE.ElderCareNavigationExecutor.update_bounded_entry_motion(node, 5.0)
    assert not finished
    node.physical_stop_since = 4.0
    node.latest_control_at = 99.4
    MODULE.ElderCareNavigationExecutor.update_bounded_entry_motion(node, 5.0)
    assert not finished
    node.latest_control_at = 100.0
    node.latest_control['standing'] = False
    MODULE.ElderCareNavigationExecutor.update_bounded_entry_motion(node, 5.0)
    assert not finished
    node.latest_control['standing'] = True
    MODULE.ElderCareNavigationExecutor.update_bounded_entry_motion(node, 5.0)
    assert finished[-1][1] == NavigationStatus.SUCCEEDED
    assert all(command == (0.0, 0.0, 0.0) for command in commands)


def test_clearance_withdrawal_never_starts_a_low_speed_lateral_correction():
    node, commands, finished = bounded_entry_node(NavigationGoal.CLEARANCE)
    node.docking_goal.pose.position.x = -1.0
    node.docking_goal.pose.position.y = 0.20
    MODULE.ElderCareNavigationExecutor.update_bounded_entry_motion(node, 1.0)
    assert commands[-1] == (-0.25, 0.0, 0.0)
    node.latest_odometry.pose.pose.position.x = -0.95
    MODULE.ElderCareNavigationExecutor.update_bounded_entry_motion(node, 2.0)
    assert commands[-1] == (0.0, 0.0, 0.0)
    assert finished[-1][1] == NavigationStatus.SUCCEEDED
    assert all(v[1] == 0.0 for v in commands)


@pytest.mark.parametrize('require_stop', [False, True])
def test_clearance_continues_while_body_is_moving_without_a_physical_dwell(
    monkeypatch, require_stop
):
    node, commands, finished = bounded_entry_node(NavigationGoal.CLEARANCE)
    node.require_physical_stop = require_stop
    node.docking_goal.pose.position.x = -0.60
    MODULE.ElderCareNavigationExecutor.update_bounded_entry_motion(node, 1.0)
    assert commands[-1][0] < 0 and not finished
    node.latest_odometry.pose.pose.position.x = -0.53
    node.latest_odometry.twist.twist.linear.x = -0.12
    node.latest_control = dict(standing=False, root_speed_mps=0.12)
    node.physical_stop_since = None

    def unexpected_wait(*_args):
        raise AssertionError('departure must not check physical settling')

    monkeypatch.setattr(MODULE, 'docking_motion_is_stable', unexpected_wait)
    monkeypatch.setattr(MODULE, 'physical_handoff_is_ready', unexpected_wait)
    MODULE.ElderCareNavigationExecutor.update_bounded_entry_motion(node, 2.0)
    assert commands[-1] == (0.0, 0.0, 0.0)
    assert finished[-1][1] == NavigationStatus.SUCCEEDED
    assert 'without a physical stop wait' in finished[-1][2]


@pytest.mark.parametrize(
    'mode,offset',
    [
        (NavigationGoal.CLEARANCE, (0.0, 0.31)),
        (NavigationGoal.CENTER_TURN, (0.51, 0.0)),
    ],
)
def test_bounded_entry_stops_if_the_free_space_envelope_is_exceeded(mode, offset):
    node, commands, finished = bounded_entry_node(mode)
    node.bounded_motion_start = copy.deepcopy(node.latest_odometry.pose.pose)
    node.latest_odometry.pose.pose.position.x, node.latest_odometry.pose.pose.position.y = offset
    MODULE.ElderCareNavigationExecutor.update_bounded_entry_motion(node, 1.0)
    assert commands == [(0.0, 0.0, 0.0)]
    assert finished[-1][1] == NavigationStatus.FAILED


@pytest.mark.parametrize(
    'mode',
    [
        NavigationGoal.CLEARANCE,
        NavigationGoal.FACE_TABLE,
        NavigationGoal.CENTER_TURN,
    ],
)
def test_bounded_entry_timeout_does_not_issue_another_motion(mode):
    node, commands, finished = bounded_entry_node(mode)
    MODULE.ElderCareNavigationExecutor.update_bounded_entry_motion(node, 36.0)
    assert commands == [(0.0, 0.0, 0.0)]
    assert finished[-1][1] == NavigationStatus.FAILED


@pytest.mark.parametrize('scale', [1.0, 0.5])
def test_cruise_limits_are_independent_of_docking(scale):
    assert MODULE.scaled_path_limits((0.6, 0.3, 0.8), scale) == pytest.approx(
        (0.6 * scale, 0.3 * scale, 0.8 * scale)
    )


@pytest.mark.parametrize('terminal_limit,expected', [(0.25, 0.25), (1.0, 1.0)])
def test_near_goal_turn_keeps_configured_learned_gait_operating_range(terminal_limit, expected):
    current = valid_goal().pose.pose
    target = valid_goal().pose.pose
    target.position.x = 0.05
    target.orientation.z, target.orientation.w = math.sin(-0.5), math.cos(-0.5)
    values, reached = MODULE.docking_command(
        current,
        target,
        (0.25, 0.12, 1.0),
        (0.025, 0.04),
        (0.08, 0.06, 0.6),
        terminal_angular_limit=terminal_limit,
    )
    assert values == pytest.approx((0.0, 0.0, -expected))
    assert not reached


@pytest.mark.parametrize(
    'limits,scale',
    [
        ((1.3, 0.3, 0.8), 1.0),
        ((0.6, 1.1, 0.8), 1.0),
        ((0.6, 0.3, math.inf), 1.0),
        ((0.0, 0.3, 0.8), 1.0),
        ((0.6, 0.3, 0.8), 0.0),
        ((0.6, 0.3, 0.8), math.nan),
    ],
)
def test_cruise_limits_reject_invalid_or_out_of_envelope_values(limits, scale):
    with pytest.raises(ValueError, match='cruise limits'):
        MODULE.scaled_path_limits(limits, scale)


@pytest.mark.parametrize('cruise_forward', [0.6, 1.0])
def test_short_lookahead_does_not_cap_straight_cruise_and_endpoint_still_slows(cruise_forward):
    current = valid_goal().pose.pose
    current.position.x = current.position.y = 0.0
    current.orientation.z, current.orientation.w = 0.0, 1.0
    path = []
    for distance in (0.0, 0.2, 0.4, 0.6, 1.0, 2.0):
        waypoint = copy.deepcopy(valid_goal().pose)
        waypoint.pose.position.x, waypoint.pose.position.y = distance, 0.0
        path.append(waypoint)
    values, _, reached = MODULE.path_follow_command(
        current,
        path,
        0,
        0.4,
        (cruise_forward, 0.3, 0.5),
        0.05,
        (0.08, 0.06, 0.1),
        0.8,
        True,
    )
    assert values == pytest.approx((cruise_forward, 0.0, 0.0))
    assert not reached
    current.position.x = 1.85
    values, _, reached = MODULE.path_follow_command(
        current,
        path,
        0,
        0.4,
        (cruise_forward, 0.3, 0.5),
        0.05,
        (0.08, 0.06, 0.1),
        0.8,
        True,
    )
    assert values == pytest.approx((0.15, 0.0, 0.0))
    assert not reached


def test_curved_cruise_slows_to_match_the_requested_heading_correction():
    current = valid_goal().pose.pose
    current.position.x = current.position.y = 0.0
    current.orientation.z, current.orientation.w = 0.0, 1.0
    path = []
    for distance in (0.41, 2.0):
        point = copy.deepcopy(valid_goal().pose)
        point.pose.position.x = distance * math.cos(0.3)
        point.pose.position.y = distance * math.sin(0.3)
        path.append(point)
    values, _, reached = MODULE.path_follow_command(
        current,
        path,
        0,
        0.4,
        (0.6, 0.3, 0.5),
        0.05,
        (0.08, 0.06, 0.1),
        0.8,
        True,
    )
    assert not reached
    assert 0 < values[0] < 0.3
    assert values[2] == pytest.approx(0.375)


def test_initial_localization_status_is_safe_before_first_odometry():
    rclpy.init()
    node = MODULE.ElderCareNavigationExecutor()
    try:
        node.receive_localization(
            String(data=json.dumps(dict(session_id='new-player', generation=0, state='idle')))
        )
        assert node.latest_odometry is None
        assert not node.docking_pose_samples
        assert node.localization_state['state'] == 'idle'
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_localization_epoch_change_stops_active_goal_and_discards_pose_history():
    node = SimpleNamespace(
        localization_epoch=('player', 1),
        localization_received=MODULE.time.monotonic(),
        localization_input=Mock(),
        tf_buffer=Mock(),
        latest_odometry=Odometry(),
        latest_odometry_stamp=123,
        latest_odometry_at=5.0,
        docking_pose_samples=[object()],
        physical_stop_since=4.0,
        current_request_id=7,
        publish_command=Mock(),
        finish=Mock(),
    )
    node.invalidate_localization = (
        lambda: MODULE.ElderCareNavigationExecutor.invalidate_localization(node)
    )
    node.clear_localization_feedback = (
        lambda: MODULE.ElderCareNavigationExecutor.clear_localization_feedback(node)
    )
    node.clear_planner_readiness = (
        lambda: MODULE.ElderCareNavigationExecutor.clear_planner_readiness(node)
    )
    MODULE.ElderCareNavigationExecutor.receive_localization(
        node,
        String(data=json.dumps(dict(session_id='player', generation=2, state='waiting_for_pose'))),
    )
    assert node.latest_odometry is None and not node.docking_pose_samples
    assert node.latest_odometry_stamp is None and node.physical_stop_since is None
    node.publish_command.assert_called_once_with((0.0, 0.0, 0.0))
    node.finish.assert_called_once_with(7, NavigationStatus.FAILED, 'localization invalidated')
    node.localization_input.reset.assert_called_once()
    node.tf_buffer.clear.assert_called_once()


def test_old_localization_samples_cannot_restore_navigation_feedback():
    now = MODULE.time.monotonic()
    node = SimpleNamespace(
        localization_state=dict(state='located', located_stamp_sec=100, located_stamp_nanosec=0),
        localization_received=now,
        localization_input=Mock(),
        process_localization=Mock(),
    )
    message = Odometry()
    message.header.frame_id = 'map'
    message.child_frame_id = 'torso_link'
    message.header.stamp.sec = 99
    MODULE.ElderCareNavigationExecutor.receive_localized_odometry(node, message)
    node.localization_input.enqueue.assert_not_called()
    message.header.stamp.sec = 100
    MODULE.ElderCareNavigationExecutor.receive_localized_odometry(node, message)
    node.localization_input.enqueue.assert_not_called()
    message.header.stamp.sec = 101
    MODULE.ElderCareNavigationExecutor.receive_localized_odometry(node, message)
    node.localization_input.enqueue.assert_called_once_with(message)
    node.process_localization.assert_called_once()


def test_base_feedback_updates_executor_directly_and_publishes_compatibility_output():
    output = Odometry()
    node = SimpleNamespace(
        localization_state={'state': 'located'},
        localization_received=MODULE.time.monotonic(),
        localization_input=Mock(),
        receive_odometry=Mock(),
        base_odometry_publisher=Mock(),
    )
    node.localization_input.drain.return_value = [output]
    MODULE.ElderCareNavigationExecutor.process_localization(node)
    node.receive_odometry.assert_called_once_with(output)
    node.base_odometry_publisher.publish.assert_called_once_with(output)


def test_clock_jump_discards_input_and_requires_new_localization_heartbeat():
    node = SimpleNamespace(invalidate_localization=Mock(), localization_received=100.0)
    MODULE.ElderCareNavigationExecutor.receive_clock_jump(node)
    node.invalidate_localization.assert_called_once()
    assert node.localization_received == 0.0


def test_stale_localization_heartbeat_revokes_pending_tf_and_cached_pose():
    node = SimpleNamespace(
        localization_state={'state': 'located'},
        localization_received=MODULE.time.monotonic() - 2.0,
        localization_input=Mock(pending=[object()]),
        latest_odometry=Odometry(),
        invalidate_localization=Mock(),
        clear_localization_feedback=Mock(),
    )
    MODULE.ElderCareNavigationExecutor.process_localization(node)
    node.clear_localization_feedback.assert_called_once()
    node.invalidate_localization.assert_not_called()
    node.localization_input.drain.assert_not_called()


def test_late_heartbeat_resets_history_even_if_it_arrives_before_stale_timer():
    node = SimpleNamespace(
        localization_epoch=('player', 1),
        localization_received=MODULE.time.monotonic() - 2.0,
        invalidate_localization=Mock(),
        clear_localization_feedback=Mock(),
        tf_buffer=Mock(),
    )
    MODULE.ElderCareNavigationExecutor.receive_localization(
        node,
        String(data=json.dumps(dict(session_id='player', generation=1, state='located'))),
    )
    node.clear_localization_feedback.assert_called_once()
    node.invalidate_localization.assert_not_called()
    node.tf_buffer.clear.assert_not_called()


def test_temporary_heartbeat_gap_stops_motion_without_finalizing_active_navigation():
    node = SimpleNamespace(
        localization_state={'state': 'located'},
        localization_received=MODULE.time.monotonic() - 2.0,
        localization_input=Mock(pending=[object()]),
        latest_odometry=Odometry(),
        latest_odometry_stamp=(10, 0),
        latest_odometry_at=100.0,
        latest_odometry_stamp_at=100.0,
        docking_pose_samples=[object()],
        docking_stable_since=100.0,
        physical_stop_since=100.0,
        current_request_id=7,
        publish_command=Mock(),
        finish=Mock(),
    )
    node.clear_localization_feedback = (
        lambda: MODULE.ElderCareNavigationExecutor.clear_localization_feedback(node)
    )
    node.invalidate_localization = (
        lambda: MODULE.ElderCareNavigationExecutor.invalidate_localization(node)
    )
    MODULE.ElderCareNavigationExecutor.process_localization(node)
    node.publish_command.assert_called_once_with((0.0, 0.0, 0.0))
    node.finish.assert_not_called()
    assert node.current_request_id == 7
    assert node.latest_odometry is None and not node.docking_pose_samples
    assert node.docking_stable_since == 0.0
    node.localization_input.reset.assert_called_once()


def test_duplicate_sample_does_not_refresh_navigation_feedback_or_output():
    node = SimpleNamespace(
        localization_state={'state': 'located'},
        localization_received=MODULE.time.monotonic(),
        localization_input=Mock(),
        receive_odometry=Mock(),
        base_odometry_publisher=Mock(),
    )
    node.localization_input.drain.return_value = []
    MODULE.ElderCareNavigationExecutor.process_localization(node)
    node.receive_odometry.assert_not_called()
    node.base_odometry_publisher.publish.assert_not_called()


def parking_test_node():
    odometry = Odometry()
    odometry.pose.pose.orientation.w = 1.0
    control = dict(
        standing=True,
        hardware_ready=True,
        state='running',
        owner='',
        root_speed_mps=0.001,
        root_angular_speed_radps=0.002,
        session_id='player',
        episode_id=10,
    )
    commands, finished = [], []

    def publish(values):
        commands.append(values)
        return values

    node = SimpleNamespace(
        parking_region=dict(
            center=[0.0, 0.0, 0.0],
            half_width=[0.03, 0.03, 0.06],
            timeout_seconds=20.0,
            session_id='player',
            episode_id=10,
        ),
        latest_control=control,
        latest_control_at=MODULE.time.monotonic(),
        latest_odometry_at=MODULE.time.monotonic(),
        latest_odometry=odometry,
        require_physical_stop=True,
        docking_stable_linear_speed=0.02,
        docking_stable_angular_speed=0.05,
        docking_stable_since=1.0,
        docking_stable_seconds=1.5,
        physical_stop_since=1.0,
        docking_started_at=0.0,
        docking_captured=True,
        gait_minimums=(0.08, 0.06, 0.1),
        parking_heading_aligned=False,
        parking_heading_settling=False,
        parking_heading_started=False,
        parking_translation_started=False,
        physics_step_rate=200.0,
        physics_state_received_at=MODULE.time.monotonic(),
        current_request_id=7,
        publish_command=publish,
        finish=lambda *args: finished.append(args),
    )
    node.align_parking_heading = (
        lambda now, yaw: MODULE.ElderCareNavigationExecutor.align_parking_heading(node, now, yaw)
    )
    node.stop_parking_motion = (
        lambda now, pose, reason: MODULE.ElderCareNavigationExecutor.stop_parking_motion(
            node, now, pose, reason
        )
    )
    return node, commands, finished


def test_validated_parking_region_handoff_preserves_the_measured_pose():
    node, commands, finished = parking_test_node()
    node.latest_odometry.pose.pose.position.x = 0.022
    node.latest_odometry.pose.pose.position.y = 0.02
    original = copy.deepcopy(node.latest_odometry)
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.0)
    assert finished[0][1] == NavigationStatus.SUCCEEDED
    assert node.latest_odometry == original
    assert commands == [(0.0, 0.0, 0.0)]


@pytest.mark.parametrize(
    'field,value',
    [
        ('root_speed_mps', 0.02),
        ('root_angular_speed_radps', 0.05),
        ('standing', False),
        ('owner', 'portable_robot_hal'),
        ('gait_amplitude', 40.0),
    ],
)
def test_parking_region_does_not_handoff_without_original_physical_stop(field, value):
    node, commands, finished = parking_test_node()
    node.latest_control[field] = value
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.0)
    assert not finished and commands == [(0.0, 0.0, 0.0)]
    assert node.docking_stable_since == 0.0


def test_stopped_outside_parking_region_fails_without_restarting_gait():
    node, commands, finished = parking_test_node()
    node.latest_odometry.pose.pose.position.x = 0.04
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.0)
    assert finished[0][1] == NavigationStatus.FAILED
    assert commands == [(0.0, 0.0, 0.0)]
    assert node.docking_captured


def test_predicted_tail_cannot_capture_when_measured_parking_heading_is_outside(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    node, commands, finished = parking_test_node()
    node.docking_captured = False
    node.parking_axis = None
    node.latest_control_at = 100.0
    node.latest_control.update(gait_phase=27, gait_cycle_steps=60, gait_amplitude=1.0)
    node.parking_region.update(
        half_width=[0.015, 0.025, 0.03],
        stop_tail_body=[0.051, -0.0195, -0.0095],
        approach_speed=0.08,
        validated_support_phases=[0, 30],
        support_tail_models={'0': [0.067, -0.006, 0.025], '30': [0.035, -0.033, -0.044]},
    )
    yaw = -0.0341746037956625
    p = node.latest_odometry.pose.pose
    p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    # Put the predicted stop exactly at the region's x/y center. The measured
    # heading remains outside even though predicted heading is inside.
    p.position.x = -(math.cos(yaw) * 0.067 - math.sin(yaw) * -0.006)
    p.position.y = -(math.sin(yaw) * 0.067 + math.cos(yaw) * -0.006)
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.0)
    assert not node.docking_captured
    assert not finished
    assert commands[-1][:2] == (0.0, 0.0)
    assert commands[-1][2] >= 0.1


@pytest.mark.parametrize('sign', [-1.0, 1.0])
def test_parking_heading_correction_uses_existing_minimum_for_either_direction(sign):
    region = dict(
        center=[0.0, 0.0, 0.0],
        half_width=[0.015, 0.025, 0.03],
        stop_tail_body=[0.067, -0.006, sign * 0.025],
        validated_support_phases=[0],
    )
    assert MODULE.parking_heading_command(region, -sign * 0.0341746, 0.1) == sign * 0.1
    assert MODULE.parking_heading_command(region, -sign * 0.0125, 0.1) == 0.0


def test_parking_heading_does_not_rotate_when_zero_and_calibrated_tail_both_fit():
    region = dict(
        center=[0.0, 0.0, 0.0],
        half_width=[0.015, 0.025, 0.03],
        stop_tail_body=[0.067, -0.006, 0.025],
        validated_support_phases=[0],
    )
    assert MODULE.parking_heading_command(region, 0.0, 0.1) == 0.0


def test_parking_heading_rejects_a_tail_that_cannot_fit_without_relaxing_bounds():
    region = dict(
        center=[0.0, 0.0, 0.0],
        half_width=[0.015, 0.025, 0.03],
        stop_tail_body=[0.067, -0.006, 0.08],
    )
    with pytest.raises(ValueError, match='does not fit'):
        MODULE.parking_heading_command(region, 0.0, 0.1)


@pytest.mark.parametrize('sign', [-1.0, 1.0])
def test_parking_heading_keeps_the_calibrated_angular_upper_bound(sign):
    region = dict(
        center=[0.0, 0.0, 0.0],
        half_width=[0.015, 0.025, 0.03],
        stop_tail_body=[0.067, -0.006, 0.025],
    )
    assert MODULE.parking_heading_command(region, -sign * 0.18, 0.1) == sign * 0.15


def test_parking_heading_uses_shortest_rotation_across_pi():
    region = dict(
        center=[0.0, 0.0, math.pi - 0.01],
        half_width=[0.015, 0.025, 0.03],
        stop_tail_body=[0.067, -0.006, 0.025],
    )
    assert MODULE.parking_heading_command(region, -math.pi + 0.02, 0.1) == -0.1


def test_parking_support_change_keeps_heading_target_and_validates_selected_tail(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    node, commands, finished = parking_test_node()
    node.docking_captured = False
    node.parking_axis = None
    node.latest_control_at = 100.0
    node.latest_control.update(gait_phase=27, gait_cycle_steps=60, gait_amplitude=1.0)
    node.parking_region.update(
        half_width=[0.015, 0.025, 0.03],
        stop_tail_body=[0.051, -0.0195, -0.0095],
        support_tail_models={'0': [0.067, -0.006, 0.025], '30': [0.035, -0.033, -0.044]},
    )
    p = node.latest_odometry.pose.pose
    yaw = -0.0125
    p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    p.position.x = -(math.cos(yaw) * 0.067 - math.sin(yaw) * -0.006) - 0.1
    p.position.y = -(math.sin(yaw) * 0.067 + math.cos(yaw) * -0.006)
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.0)
    assert not node.docking_captured and commands[-1][2] == 0.0
    p.position.x += 0.1
    node.latest_control['gait_phase'] = 3
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.1)
    assert not node.docking_captured and commands[-1][2] == 0.0
    node.latest_control['gait_phase'] = 27
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.2)
    assert node.docking_captured and commands[-1] == (0.0, 0.0, 0.0)
    assert not finished


def test_parking_rotation_finishes_and_settles_before_calibrated_translation(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    node, commands, finished = parking_test_node()
    node.docking_captured = False
    node.parking_axis = None
    node.latest_control_at = node.latest_odometry_at = 100.0
    node.latest_control.update(gait_phase=27, gait_cycle_steps=60, gait_amplitude=1.0)
    p = node.latest_odometry.pose.pose
    p.position.x = -0.3
    yaw = -0.1
    p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.0)
    assert commands[-1][:2] == (0.0, 0.0) and commands[-1][2] > 0
    assert not node.parking_heading_aligned
    target, _ = MODULE.parking_heading_target(node.parking_region)
    p.orientation.z, p.orientation.w = math.sin(target / 2), math.cos(target / 2)
    node.latest_control['owner'] = 'nav2'
    node.latest_control['root_angular_speed_radps'] = 0.1
    node.physical_stop_since = None
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.1)
    assert commands[-1] == (0.0, 0.0, 0.0)
    assert node.parking_heading_settling and not node.parking_heading_aligned
    node.latest_control.update(owner='', root_angular_speed_radps=0.002)
    node.physical_stop_since = 3.4
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 4.0)
    assert commands[-1] == (0.0, 0.0, 0.0) and not node.parking_heading_aligned
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 5.0)
    assert commands[-1] == (0.0, 0.0, 0.0) and not node.parking_heading_aligned
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 5.6)
    assert node.parking_heading_aligned
    assert commands[-1][0] == 0.08 and commands[-1][2] == 0.0
    assert not finished


def test_parking_reserves_stop_tail_before_base_passes_center(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    node, commands, finished = parking_test_node()
    node.docking_captured = False
    node.parking_heading_aligned = True
    node.parking_axis = 0
    node.parking_start_pose = (-0.4, 0.0, 0.0)
    node.latest_control_at = 100.0
    node.latest_control.update(gait_phase=27, gait_cycle_steps=60, gait_amplitude=1.0)
    node.parking_region.update(stop_tail_body=[0.067, 0.04, 0.0])
    node.latest_odometry.pose.pose.position.x = -0.05
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.0)
    assert node.docking_captured and commands == [(0.0, 0.0, 0.0)]
    assert node.parking_stop_reason == 'predicted_stop_reached_center'
    assert node.latest_odometry.pose.pose.position.x < 0.0
    assert not finished


def test_heading_drift_in_calibrated_translation_stops_without_mixing_turn(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    node, commands, finished = parking_test_node()
    node.docking_captured = False
    node.parking_heading_aligned = True
    node.parking_translation_started = True
    node.latest_control_at = 100.0
    node.latest_control.update(gait_phase=27, gait_cycle_steps=60, gait_amplitude=1.0)
    pose = node.latest_odometry.pose.pose
    pose.position.x = -0.3
    pose.orientation.z, pose.orientation.w = math.sin(0.07 / 2), math.cos(0.07 / 2)
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.0)
    assert node.docking_captured and commands == [(0.0, 0.0, 0.0)]
    assert node.parking_stop_reason == 'measured_heading_left_region'
    assert not finished


def test_calibrated_heading_feedback_corrects_moving_drift_below_turn_step(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    node, commands, finished = parking_test_node()
    node.docking_captured = False
    node.parking_heading_aligned = node.parking_translation_started = True
    node.parking_axis = 0
    node.parking_start_pose = (-0.4, 0.0, 0.0)
    node.latest_control_at = 100.0
    node.latest_control.update(gait_phase=27, gait_cycle_steps=60, gait_amplitude=40.0)
    node.parking_region.update(
        half_width=[0.015, 0.025, 0.03],
        approach_angular_bias=0.04,
        approach_yaw_gain=1.2,
        support_tail_models={'0': [0.058, -0.018, -0.003], '30': [0.070, -0.021, 0.029]},
    )
    p = node.latest_odometry.pose.pose
    p.position.x = -0.2
    p.orientation.z, p.orientation.w = math.sin(-0.012 / 2), math.cos(-0.012 / 2)
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.0)
    assert commands[-1][0] == 0.08
    assert commands[-1][2] == pytest.approx(0.0544)
    assert commands[-1][2] < node.gait_minimums[2]
    assert not node.docking_captured and not finished


def test_heading_feedback_capture_fits_both_calibrated_support_stops(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    node, commands, finished = parking_test_node()
    node.docking_captured = False
    node.parking_heading_aligned = node.parking_translation_started = True
    node.parking_axis = 0
    node.parking_start_pose = (-0.4, 0.0, 0.0)
    node.latest_control_at = 100.0
    node.latest_control.update(gait_phase=27, gait_cycle_steps=60, gait_amplitude=40.0)
    node.parking_region.update(
        half_width=[0.015, 0.025, 0.03],
        approach_angular_bias=0.04,
        approach_yaw_gain=1.2,
        support_tail_models={'0': [0.058, -0.018, -0.003], '30': [0.070, -0.021, 0.029]},
    )
    p = node.latest_odometry.pose.pose
    p.position.x, p.position.y = -0.065, 0.02
    p.orientation.z, p.orientation.w = math.sin(-0.01 / 2), math.cos(-0.01 / 2)
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.0)
    assert node.docking_captured and node.parking_stop_reason == 'predicted_region'
    assert commands == [(0.0, 0.0, 0.0)] and not finished


def test_alignment_is_rechecked_if_translation_was_held_at_zero(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    node, commands, finished = parking_test_node()
    node.docking_captured = False
    node.parking_axis = None
    node.parking_heading_aligned = True
    node.latest_control_at = node.latest_odometry_at = 100.0
    node.latest_control.update(gait_phase=27, gait_cycle_steps=60)
    node.latest_odometry.pose.pose.position.x = -0.3

    def held(values):
        commands.append(values)
        return (0.0, 0.0, 0.0)

    node.publish_command = held
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.0)
    assert not node.parking_translation_started
    node.latest_control['owner'] = 'other_arm_command'
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.1)
    assert commands[-1] == (0.0, 0.0, 0.0)
    assert not node.parking_heading_aligned and not finished


def test_zero_position_error_inside_region_never_starts_a_stride(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    node, commands, finished = parking_test_node()
    node.docking_captured = False
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.0)
    assert commands == [(0.0, 0.0, 0.0)] and node.docking_captured
    assert node.parking_stop_reason == 'already_inside_region'
    assert not finished


@pytest.mark.parametrize('center,speed', [([0.4, 0.0, 0.0], 0.3), ([0.0, 0.4, 0.0], 0.08)])
def test_parking_speed_must_match_its_calibrated_motion_axis(monkeypatch, center, speed):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    node, commands, finished = parking_test_node()
    node.docking_captured = False
    node.parking_axis = None
    node.latest_control_at = 100.0
    node.latest_control.update(gait_phase=27, gait_cycle_steps=60)
    node.parking_region.update(center=center, approach_speed=speed)
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.0)
    assert commands == [(0.0, 0.0, 0.0)] and finished[-1][1] == NavigationStatus.FAILED


def test_reverse_parking_cannot_reuse_a_forward_stop_model(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    node, commands, finished = parking_test_node()
    node.docking_captured = False
    node.parking_axis = None
    node.latest_control_at = 100.0
    node.latest_control.update(gait_phase=27, gait_cycle_steps=60)
    node.parking_region['center'][0] = -0.3
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.0)
    assert commands == [(0.0, 0.0, 0.0)] and finished[-1][1] == NavigationStatus.FAILED


def test_rotation_cannot_skip_stop_confirmation_when_angular_speed_was_small(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    node, commands, finished = parking_test_node()
    node.docking_captured = False
    node.parking_axis = None
    node.latest_control_at = node.latest_odometry_at = 100.0
    node.latest_control.update(gait_phase=27, gait_cycle_steps=60)
    pose = node.latest_odometry.pose.pose
    pose.position.x = -0.3
    pose.orientation.z, pose.orientation.w = math.sin(-0.1 / 2), math.cos(-0.1 / 2)
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.0)
    target, _ = MODULE.parking_heading_target(node.parking_region)
    pose.orientation.z, pose.orientation.w = math.sin(target / 2), math.cos(target / 2)
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.1)
    assert node.parking_heading_settling and not node.parking_heading_aligned
    assert commands[-1] == (0.0, 0.0, 0.0)
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.2)
    assert commands[-1] == (0.0, 0.0, 0.0) and not node.parking_heading_aligned
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 4.8)
    assert node.parking_heading_aligned and commands[-1][0] == 0.08
    assert not finished


@pytest.mark.parametrize('step', [0.01, 0.005, 0.0025])
def test_parking_phase_prediction_keeps_policy_rate_across_physics_substeps(monkeypatch, step):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    node = SimpleNamespace()
    MODULE.ElderCareNavigationExecutor.receive_simulation_state(
        node, String(data=json.dumps(dict(actual_realtime_factor=0.5, physics_step_s=step)))
    )
    assert node.physics_step_rate == 50.0 and node.physics_state_received_at == 100.0


@pytest.mark.parametrize('factor,step', [(True, 0.005), (-0.1, 0.005), (1.0, 0.0), (1.0, math.inf)])
def test_bad_physics_timing_cannot_reuse_cached_gait_rate(factor, step):
    node = SimpleNamespace(physics_step_rate=200.0, physics_state_received_at=100.0)
    MODULE.ElderCareNavigationExecutor.receive_simulation_state(
        node, String(data=json.dumps(dict(actual_realtime_factor=factor, physics_step_s=step)))
    )
    assert node.physics_step_rate is None and node.physics_state_received_at == 0.0


@pytest.mark.parametrize('fault', ['missing_rate', 'stale_rate', 'missing_phase'])
def test_alignment_cannot_move_without_fresh_physical_phase_timing(monkeypatch, fault):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    node, commands, finished = parking_test_node()
    node.docking_captured = False
    node.latest_control_at = 100.0
    node.latest_control.update(gait_phase=27, gait_cycle_steps=60)
    node.latest_odometry.pose.pose.orientation.z = math.sin(-0.1 / 2)
    node.latest_odometry.pose.pose.orientation.w = math.cos(-0.1 / 2)
    if fault == 'missing_rate':
        node.physics_step_rate = None
    elif fault == 'stale_rate':
        node.physics_state_received_at = 97.0
    else:
        node.latest_control['gait_cycle_steps'] = 0
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.0)
    assert commands == [(0.0, 0.0, 0.0)]
    assert finished[-1][1] == NavigationStatus.FAILED
    assert not node.parking_heading_aligned


def test_frozen_physics_keeps_parking_pending_with_zero_motion(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    node, commands, finished = parking_test_node()
    node.docking_captured = False
    node.physics_step_rate = 0.0
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.0)
    assert commands == [(0.0, 0.0, 0.0)] and not finished
    assert not node.parking_heading_aligned


@pytest.mark.parametrize('invalid', ['episode', 'session', 'budget'])
def test_parking_region_always_stops_on_invalid_episode_or_exhausted_budget(invalid):
    node, commands, finished = parking_test_node()
    if invalid == 'episode':
        node.latest_control['episode_id'] = 11
    if invalid == 'session':
        node.latest_control['session_id'] = 'previous'
    MODULE.ElderCareNavigationExecutor.update_parking_region(
        node, 21.0 if invalid == 'budget' else 3.0
    )
    assert finished[0][1] == NavigationStatus.FAILED
    assert commands == [(0.0, 0.0, 0.0)]


def clock_from_odometry(odometry):
    return lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(
            nanoseconds=(odometry.header.stamp.sec * 1_000_000_000 + odometry.header.stamp.nanosec)
        )
    )


def valid_goal():
    message = NavigationGoal()
    message.request_id = 7
    message.mode = NavigationGoal.TARGET
    message.pose.header.frame_id = 'map'
    message.pose.pose.orientation.w = 1.0
    return message


def stopped_physical_control():
    return dict(
        standing=True,
        hardware_ready=True,
        state='running',
        root_speed_mps=0.01,
        root_angular_speed_radps=0.02,
        session_id='player',
        episode_id=10,
    )


@pytest.mark.parametrize(
    'field,value',
    [
        ('standing', False),
        ('hardware_ready', False),
        ('state', 'ready'),
        ('root_speed_mps', 0.02),
        ('root_speed_mps', float('nan')),
        ('root_speed_mps', True),
        ('root_angular_speed_radps', 0.05),
        ('root_angular_speed_radps', -1.0),
    ],
)
def test_physical_handoff_retains_original_full_vector_hardware_thresholds(field, value):
    control = stopped_physical_control()
    assert MODULE.physical_control_is_stable(control)
    control[field] = value
    assert not MODULE.physical_control_is_stable(control)


def test_planar_odometry_cannot_hide_vertical_body_motion_at_handoff(monkeypatch):
    now = [10.0]
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node = SimpleNamespace(
        require_physical_stop=True,
        latest_odometry=Odometry(),
        docking_stable_linear_speed=0.02,
        docking_stable_angular_speed=0.05,
        latest_control=stopped_physical_control(),
        latest_control_at=10.0,
        physical_stop_since=8.0,
        docking_stable_seconds=1.5,
    )
    assert MODULE.physical_handoff_is_ready(node, now[0])
    node.latest_control['root_speed_mps'] = 0.037
    assert MODULE.odometry_is_stable(node.latest_odometry, 0.02, 0.05)
    assert not MODULE.docking_motion_is_stable(node)
    assert not MODULE.physical_handoff_is_ready(node, now[0])
    node.latest_control = stopped_physical_control()
    now[0] = 10.5
    assert not MODULE.physical_handoff_is_ready(node, now[0])


def test_physical_stop_span_resets_for_bad_samples_gaps_and_new_episodes(monkeypatch):
    from std_msgs.msg import String
    import json

    now = [10.0]
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node = SimpleNamespace(
        latest_control={},
        latest_control_at=0.0,
        physical_stop_since=None,
        physical_stop_episode=None,
        execution_clock=SimpleNamespace(now=lambda: now[0]),
    )

    def receive(control):
        MODULE.ElderCareNavigationExecutor.receive_control_state(
            node, String(data=json.dumps(control))
        )

    receive(stopped_physical_control())
    assert node.physical_stop_since == 10.0
    now[0] = 10.1
    receive(dict(stopped_physical_control(), root_speed_mps=0.037))
    assert node.physical_stop_since is None
    now[0] = 10.2
    receive(stopped_physical_control())
    assert node.physical_stop_since == 10.2
    now[0] = 11.0
    receive(stopped_physical_control())
    assert node.physical_stop_since == 11.0
    now[0] = 11.1
    receive(dict(stopped_physical_control(), episode_id=11))
    assert node.physical_stop_since == 11.1
    MODULE.ElderCareNavigationExecutor.receive_control_state(node, String(data='malformed'))
    assert node.physical_stop_since is None and node.latest_control == {}


def planner_recovery_node():
    commands, statuses, finished, callbacks = [], [], [], []
    future = SimpleNamespace(result=lambda: object(), add_done_callback=callbacks.append)
    odometry = Odometry()
    node = SimpleNamespace(
        current_request_id=7,
        finalized=set(),
        cancel_requested=set(),
        planner_recovery_attempted=False,
        planner_recovery_future=None,
        execution_clock=SimpleNamespace(now=lambda: 3.0),
        pending_since=1.0,
        server_wait_timeout=15.0,
        latest_odometry=odometry,
        latest_odometry_at=MODULE.time.monotonic(),
        docking_stable_linear_speed=0.02,
        docking_stable_angular_speed=0.05,
        costmap_clear_client=SimpleNamespace(
            service_is_ready=lambda: True, call_async=lambda _: future
        ),
        publish_command=commands.append,
        publish_status=lambda *args: statuses.append(args),
        finish=lambda *args: finished.append(args),
        current_handle=object(),
        pending_goal=None,
        planner_recovery_done=lambda request_id,
        done: MODULE.ElderCareNavigationExecutor.planner_recovery_done(node, request_id, done),
    )
    return node, future, commands, statuses, finished, callbacks


def test_planning_abort_refreshes_once_without_motion_or_extended_deadline():
    node, future, commands, statuses, finished, callbacks = planner_recovery_node()
    original = valid_goal()
    assert MODULE.ElderCareNavigationExecutor.try_planner_recovery(
        node, 7, original, GoalStatus.STATUS_ABORTED
    )
    assert commands == [(0.0, 0.0, 0.0)] and node.pending_goal is original
    assert node.pending_since == 1.0 and node.current_handle is None
    callbacks[0](future)
    assert node.planner_recovery_future is None and node.next_send_at == 5.0
    assert not finished and statuses[-1][1] == NavigationStatus.ACTIVE
    assert not MODULE.ElderCareNavigationExecutor.try_planner_recovery(
        node, 7, original, GoalStatus.STATUS_ABORTED
    )


@pytest.mark.parametrize(
    'condition',
    [
        'canceled',
        'obsolete',
        'finalized',
        'moving',
        'stale',
        'no_service',
        'deadline',
        'direct',
        'no_original',
        'not_aborted',
    ],
)
def test_planning_recovery_rejects_unsafe_or_noncurrent_requests(condition):
    node, future, commands, statuses, finished, callbacks = planner_recovery_node()
    original = valid_goal()
    status = GoalStatus.STATUS_ABORTED
    if condition == 'canceled':
        node.cancel_requested.add(7)
    elif condition == 'obsolete':
        node.current_request_id = 8
    elif condition == 'finalized':
        node.finalized.add(7)
    elif condition == 'moving':
        node.latest_odometry.twist.twist.linear.x = 0.021
    elif condition == 'stale':
        node.latest_odometry_at -= 1.0
    elif condition == 'no_service':
        node.costmap_clear_client.service_is_ready = lambda: False
    elif condition == 'deadline':
        node.pending_since = -11.0
    elif condition == 'direct':
        original.mode = NavigationGoal.DIRECT
    elif condition == 'no_original':
        original = None
    elif condition == 'not_aborted':
        status = GoalStatus.STATUS_CANCELED
    assert not MODULE.ElderCareNavigationExecutor.try_planner_recovery(node, 7, original, status)
    assert not commands and not statuses and not callbacks


@pytest.mark.parametrize('condition', ['canceled', 'obsolete', 'finalized', 'different_future'])
def test_delayed_costmap_response_cannot_revive_canceled_request(condition):
    node, future, commands, statuses, finished, callbacks = planner_recovery_node()
    assert MODULE.ElderCareNavigationExecutor.try_planner_recovery(
        node, 7, valid_goal(), GoalStatus.STATUS_ABORTED
    )
    if condition == 'canceled':
        node.cancel_requested.add(7)
    elif condition == 'obsolete':
        node.current_request_id = 8
    elif condition == 'finalized':
        node.finalized.add(7)
    else:
        node.planner_recovery_future = object()
    callbacks[0](future)
    assert not hasattr(node, 'next_send_at') and not finished


def test_failed_costmap_refresh_fails_original_request_instead_of_replanning():
    node, future, commands, statuses, finished, callbacks = planner_recovery_node()
    assert MODULE.ElderCareNavigationExecutor.try_planner_recovery(
        node, 7, valid_goal(), GoalStatus.STATUS_ABORTED
    )
    future.result = lambda: None
    callbacks[0](future)
    assert finished[-1][1] == NavigationStatus.FAILED
    assert not hasattr(node, 'next_send_at')


def test_waiting_costmap_response_keeps_original_server_timeout():
    node, future, commands, statuses, finished, callbacks = planner_recovery_node()
    assert MODULE.ElderCareNavigationExecutor.try_planner_recovery(
        node, 7, valid_goal(), GoalStatus.STATUS_ABORTED
    )
    node.execution_clock = SimpleNamespace(paused=False, now=lambda: 17.0)
    node.next_send_at = 1.0
    node.update_path_following = lambda: None
    node.update_docking = lambda: None
    MODULE.ElderCareNavigationExecutor.tick(node)
    assert finished[-1][1] == NavigationStatus.FAILED and node.pending_goal is None


def test_action_endpoint_during_planner_activation_cannot_start_path_planning():
    goal = valid_goal()
    node = SimpleNamespace(
        execution_clock=SimpleNamespace(paused=False, now=lambda: 1.0),
        pending_goal=goal,
        pending_since=0.0,
        server_wait_timeout=15.0,
        next_send_at=0.0,
        planner_recovery_future=None,
        update_path_following=Mock(),
        update_docking=Mock(),
        action_client=Mock(),
        planner_is_ready=Mock(return_value=False),
        publish_command=Mock(),
        inflight_goals={},
        docking_lead_distance=0.0,
        goal_response=Mock(),
    )
    node.action_client.server_is_ready.return_value = True
    MODULE.ElderCareNavigationExecutor.tick(node)
    node.action_client.send_goal_async.assert_not_called()
    assert node.pending_goal is goal
    node.publish_command.assert_called_once_with((0.0, 0.0, 0.0))
    node.planner_is_ready.return_value = True
    MODULE.ElderCareNavigationExecutor.tick(node)
    node.action_client.send_goal_async.assert_called_once()
    assert node.pending_goal is None


@pytest.mark.parametrize('state,ready', [(0, False), (2, False), (13, False), (3, True)])
def test_planner_dispatch_requires_fresh_active_lifecycle_reply(monkeypatch, state, ready):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    future = Mock()
    future.done.return_value = True
    future.result.return_value = SimpleNamespace(current_state=SimpleNamespace(id=state))
    node = SimpleNamespace(
        planner_state_client=Mock(),
        planner_state_future=future,
        planner_state_requested_at=99.9,
        planner_state_checked_at=0.0,
        planner_active=False,
    )
    node.planner_state_client.service_is_ready.return_value = True
    assert MODULE.ElderCareNavigationExecutor.planner_is_ready(node) is ready


def test_delayed_consumption_of_old_active_reply_cannot_authorize_new_request(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    future = Mock()
    future.done.return_value = True
    future.result.return_value = SimpleNamespace(current_state=SimpleNamespace(id=3))
    node = SimpleNamespace(
        planner_state_client=Mock(),
        planner_state_future=future,
        planner_state_requested_at=90.0,
        planner_state_checked_at=0.0,
        planner_active=False,
    )
    node.planner_state_client.service_is_ready.return_value = True
    assert not MODULE.ElderCareNavigationExecutor.planner_is_ready(node)
    node.planner_state_client.call_async.assert_called_once()


def test_localization_invalidation_discards_in_flight_planner_readiness_query():
    future = Mock()
    node = SimpleNamespace(
        clear_localization_feedback=Mock(),
        planner_active=True,
        planner_state_checked_at=100.0,
        planner_state_future=future,
        planner_state_client=Mock(),
        current_request_id=0,
    )
    node.clear_planner_readiness = (
        lambda: MODULE.ElderCareNavigationExecutor.clear_planner_readiness(node)
    )
    MODULE.ElderCareNavigationExecutor.invalidate_localization(node)
    assert not node.planner_active and node.planner_state_checked_at == 0.0
    assert node.planner_state_future is None
    node.planner_state_client.remove_pending_request.assert_called_once_with(future)
    future.cancel.assert_called_once()


def test_planner_service_restart_cannot_reuse_old_active_reply(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    old = Mock()
    old.done.return_value = True
    old.result.return_value = SimpleNamespace(current_state=SimpleNamespace(id=3))
    node = SimpleNamespace(
        planner_state_client=Mock(),
        planner_state_future=old,
        planner_state_requested_at=99.9,
        planner_state_checked_at=99.8,
        planner_active=True,
    )
    node.clear_planner_readiness = (
        lambda: MODULE.ElderCareNavigationExecutor.clear_planner_readiness(node)
    )
    node.planner_state_client.service_is_ready.return_value = False
    assert not MODULE.ElderCareNavigationExecutor.planner_is_ready(node)
    now[0] = 100.1
    node.planner_state_client.service_is_ready.return_value = True
    assert not MODULE.ElderCareNavigationExecutor.planner_is_ready(node)
    old.cancel.assert_called_once()
    node.planner_state_client.call_async.assert_called_once()


def test_unresponsive_planner_query_is_canceled_without_becoming_ready(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    old = Mock()
    old.done.return_value = False
    node = SimpleNamespace(
        planner_state_client=Mock(),
        planner_state_future=old,
        planner_state_requested_at=97.0,
        planner_state_checked_at=96.0,
        planner_active=True,
    )
    node.planner_state_client.service_is_ready.return_value = True
    assert not MODULE.ElderCareNavigationExecutor.planner_is_ready(node)
    old.cancel.assert_called_once()
    node.planner_state_client.remove_pending_request.assert_called_once_with(old)
    node.planner_state_client.call_async.assert_called_once()


def test_late_costmap_response_cannot_extend_original_planning_budget():
    node, future, commands, statuses, finished, callbacks = planner_recovery_node()
    assert MODULE.ElderCareNavigationExecutor.try_planner_recovery(
        node, 7, valid_goal(), GoalStatus.STATUS_ABORTED
    )
    node.execution_clock = SimpleNamespace(now=lambda: 15.0)
    callbacks[0](future)
    assert finished[-1][1] == NavigationStatus.FAILED
    assert not hasattr(node, 'next_send_at')


def test_replanning_delay_does_not_postpone_original_timeout_check():
    node, future, commands, statuses, finished, callbacks = planner_recovery_node()
    node.pending_goal = valid_goal()
    node.execution_clock = SimpleNamespace(paused=False, now=lambda: 17.0)
    node.next_send_at = 18.0
    node.update_path_following = lambda: None
    node.update_docking = lambda: None
    MODULE.ElderCareNavigationExecutor.tick(node)
    assert finished[-1][1] == NavigationStatus.FAILED


@pytest.mark.parametrize(
    'mode, changed, reused',
    [
        (NavigationGoal.TARGET, False, True),
        (NavigationGoal.TARGET, True, False),
        (NavigationGoal.DIRECT, False, False),
        (NavigationGoal.RETREAT, False, False),
    ],
)
def test_braking_calibration_reuse_is_limited_to_identical_target_goal(mode, changed, reused):
    original = valid_goal()
    key = MODULE.docking_calibration_key(original)
    calibration = ((0.04, -0.01, 0.03), (0.08, 0.0, 0.10))
    goal = valid_goal()
    goal.mode = mode
    if changed:
        goal.pose.pose.position.x = 0.10
    node = SimpleNamespace(
        goal_frame='map',
        supersede_current=lambda _: None,
        execution_clock=SimpleNamespace(now=lambda: 1.0),
        direct_tolerances=(0.05, 0.08),
        publish_status=lambda *_: None,
        tick=lambda: None,
        docking_calibrations={key: calibration},
        docking_drive_bias=(0.03, 0.02, 0.01),
    )
    MODULE.ElderCareNavigationExecutor.receive_goal(node, goal)
    assert (node.docking_capture_bias, node.docking_bias_motion) == (
        calibration if reused else ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    )
    assert node.docking_drive_bias is None


@pytest.mark.parametrize(
    'mode',
    [NavigationGoal.TARGET, NavigationGoal.DIRECT, NavigationGoal.TRANSIT, NavigationGoal.RETREAT],
)
def test_optional_direct_braking_cache_keeps_modes_isolated(mode):
    goal = valid_goal()
    goal.mode = mode
    key = MODULE.docking_calibration_key(goal, True)
    if mode in (NavigationGoal.TRANSIT, NavigationGoal.RETREAT):
        assert key is None
        return
    assert key is not None
    goal.pose.pose.position.x += 0.001
    assert MODULE.docking_calibration_key(goal, True) != key
    goal.pose.pose.position.x -= 0.001
    goal.mode = NavigationGoal.DIRECT if mode == NavigationGoal.TARGET else NavigationGoal.TARGET
    assert MODULE.docking_calibration_key(goal, True) != key


@pytest.mark.parametrize('mode', [NavigationGoal.TARGET, NavigationGoal.DIRECT])
@pytest.mark.parametrize('moving_capture', [False, True])
def test_successful_stop_cache_is_only_actual_current_moving_capture(
    monkeypatch, mode, moving_capture
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.active_docking_mode = mode
    node.latest_control = stopped_physical_control()
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.physical_stop_since = now[0] - 2.0
    node.docking_stable_since = now[0] - 2.0
    node.docking_captured = True
    node.docking_stable_seconds = 1.5
    node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x + 0.02
    node.latest_odometry.twist.twist.linear.x = 0.0
    node.docking_capture_pose = Odometry().pose.pose
    node.docking_capture_pose.position.x = node.docking_goal.pose.position.x
    node.docking_capture_pose.orientation.w = 1.0
    node.docking_capture_motion = (0.08, 0.0, 0.0)
    node.docking_capture_was_moving = moving_capture
    goal = valid_goal()
    goal.mode = mode
    node.docking_calibration_key = MODULE.docking_calibration_key(goal, True)
    node.docking_calibrations = {}
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert finished[-1][1] == NavigationStatus.SUCCEEDED
    if moving_capture:
        assert node.docking_calibrations[node.docking_calibration_key][0] == pytest.approx(
            (0.02, 0.0, 0.0)
        )
        assert node.docking_calibrations[node.docking_calibration_key][1] == (0.08, 0.0, 0.0)
    else:
        assert node.docking_calibrations == {}


@pytest.mark.parametrize(
    'mode',
    [NavigationGoal.TARGET, NavigationGoal.DIRECT, NavigationGoal.TRANSIT, NavigationGoal.RETREAT],
)
@pytest.mark.parametrize('physical,moving_capture', [(True, False), (True, True), (False, False)])
def test_failed_stationary_capture_preserves_previous_physical_braking_measurement(
    monkeypatch, mode, physical, moving_capture
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = physical
    node.active_docking_mode = mode
    node.latest_control = stopped_physical_control()
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.physical_stop_since = node.docking_stable_since = now[0] - 2.0
    node.docking_captured = True
    node.docking_stable_seconds = 1.5
    node.latest_odometry.twist.twist.linear.x = 0.0
    node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x + 0.09
    node.docking_capture_pose = copy.deepcopy(node.latest_odometry.pose.pose)
    node.docking_capture_pose.position.x -= 0.001
    node.docking_capture_was_moving = moving_capture
    node.docking_capture_motion = (0.08, 0.0, 0.0)
    previous_bias = (-0.04, 0.01, -0.01)
    previous_motion = (-0.08, 0.06, 0.0)
    node.docking_capture_bias = previous_bias
    node.docking_bias_motion = previous_motion
    node.docking_calibration_key = ('actual-current-request',)
    node.docking_calibrations = {node.docking_calibration_key: (previous_bias, previous_motion)}
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert commands[-1] == (0.0, 0.0, 0.0) and not finished and not node.docking_captured
    if physical and not moving_capture and mode != NavigationGoal.RETREAT:
        assert node.docking_capture_bias == previous_bias
        assert node.docking_bias_motion == previous_motion
        assert node.docking_calibrations[node.docking_calibration_key] == (
            previous_bias,
            previous_motion,
        )
    else:
        assert node.docking_capture_bias == pytest.approx((0.001, 0.0, 0.0))
        assert (
            node.docking_calibrations[node.docking_calibration_key][0] == node.docking_capture_bias
        )
    assert node.docking_drive_bias is None and node.docking_stable_since == 0.0


def path_braking_node(mode=NavigationGoal.TARGET):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    now[0] = 10.0
    node.require_physical_stop = True
    node.active_docking_mode = mode
    node.docking_stable_seconds = 1.5
    node.latest_control = stopped_physical_control()
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.physical_stop_since = node.retreat_transition_stable_since = now[0] - 1.5
    node.retreat_braking = True
    node.docking_capture_bias = (0.0, 0.0, 0.0)
    node.docking_transition_pose = Odometry().pose.pose
    node.docking_transition_pose.position.x = 0.10
    node.docking_transition_pose.orientation.w = 1.0
    node.latest_odometry.pose.pose.position.x = 0.60
    return node, now, commands, finished


@pytest.mark.parametrize('mode', [NavigationGoal.TARGET, NavigationGoal.TRANSIT])
@pytest.mark.parametrize('direction', [-1.0, 1.0])
def test_path_braking_initializes_only_bounded_actual_stop_offset(monkeypatch, mode, direction):
    node, now, commands, finished = path_braking_node(mode)
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.latest_odometry.pose.pose.position.x = 0.10 + direction * 0.50
    node.latest_odometry.pose.pose.orientation.z = math.sin(direction * 0.20 / 2.0)
    node.latest_odometry.pose.pose.orientation.w = math.cos(direction * 0.20 / 2.0)
    node.docking_transition_motion = (direction * 0.12, 0.0, direction * 0.3)
    node.docking_goal.pose.position.x = node.latest_odometry.pose.pose.position.x + direction * 0.20
    node.docking_goal.pose.orientation.z = math.sin(direction * 0.40 / 2.0)
    node.docking_goal.pose.orientation.w = math.cos(direction * 0.40 / 2.0)
    assert not MODULE.ElderCareNavigationExecutor.update_docking_transition(node, now[0])
    assert node.docking_capture_bias == pytest.approx((direction * 0.06, 0.0, direction * 0.08))
    assert node.docking_drive_bias == pytest.approx(node.docking_capture_bias)
    assert node.docking_transition_pose is None and not node.retreat_braking
    assert commands == [(0.0, 0.0, 0.0)] and not finished


@pytest.mark.parametrize(
    'invalid',
    [
        'control_stale',
        'standing',
        'physical_speed',
        'angular_speed',
        'odom_speed',
        'physical_span',
        'planar_span',
    ],
)
def test_path_braking_never_learns_before_original_physical_stop(monkeypatch, invalid):
    node, now, commands, finished = path_braking_node()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    if invalid == 'control_stale':
        node.latest_control_at = now[0] - 0.5
    elif invalid == 'standing':
        node.latest_control['standing'] = False
    elif invalid == 'physical_speed':
        node.latest_control['root_speed_mps'] = 0.02
    elif invalid == 'angular_speed':
        node.latest_control['root_angular_speed_radps'] = 0.05
    elif invalid == 'odom_speed':
        node.latest_odometry.twist.twist.linear.x = 0.021
    elif invalid == 'physical_span':
        node.physical_stop_since = now[0] - 1.49
    else:
        node.retreat_transition_stable_since = now[0] - 1.49
    waiting = MODULE.ElderCareNavigationExecutor.update_docking_transition(node, now[0])
    assert node.docking_capture_bias == (0.0, 0.0, 0.0)
    assert commands == [(0.0, 0.0, 0.0)] and not finished
    if invalid in ('control_stale', 'odom_speed', 'planar_span'):
        assert waiting and node.docking_transition_pose is not None and node.retreat_braking
    else:
        assert not waiting and node.docking_transition_pose is None and not node.retreat_braking


@pytest.mark.parametrize('mode', [NavigationGoal.TARGET, NavigationGoal.TRANSIT])
def test_vertical_sway_allows_original_navigation_correction_but_not_handoff(monkeypatch, mode):
    node, now, commands, finished = path_braking_node(mode)
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.latest_control['root_speed_mps'] = 0.04
    node.physical_stop_since = None
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert node.docking_transition_pose is None and node.docking_capture_bias == (0.0, 0.0, 0.0)
    assert any(abs(value) > 0.0 for value in commands[-1][:2])
    assert not node.docking_captured and not finished


@pytest.mark.parametrize('reached', [False, True])
def test_path_braking_preserves_existing_goal_calibration_and_avoids_extra_movement(
    monkeypatch, reached
):
    node, now, commands, finished = path_braking_node()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.docking_capture_bias = (0.04, 0.01, 0.03)
    if reached:
        node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x
    assert not MODULE.ElderCareNavigationExecutor.update_docking_transition(node, now[0])
    assert node.docking_capture_bias == (0.04, 0.01, 0.03)
    assert node.docking_drive_bias == (0.0, 0.0, 0.0)
    assert commands == [(0.0, 0.0, 0.0)] and not finished


@pytest.mark.parametrize('mode', [NavigationGoal.TARGET, NavigationGoal.TRANSIT])
def test_path_braking_opposite_correction_cannot_reuse_forward_offset(monkeypatch, mode):
    node, now, commands, finished = path_braking_node(mode)
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.docking_transition_motion = (0.12, 0.0, 0.3)
    assert not MODULE.ElderCareNavigationExecutor.update_docking_transition(node, now[0])
    assert node.docking_capture_bias == pytest.approx((0.06, 0.0, 0.0))
    assert node.docking_bias_motion == (0.12, 0.0, 0.3)
    assert node.docking_drive_bias == (0.0, 0.0, 0.0)
    assert commands == [(0.0, 0.0, 0.0)] and not finished


def test_path_braking_keeps_actual_same_direction_cached_motion(monkeypatch):
    node, now, commands, finished = path_braking_node()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.latest_odometry.pose.pose.position.x = 0.20
    node.docking_capture_bias = (0.04, 0.01, 0.03)
    node.docking_bias_motion = (0.12, 0.0, 0.3)
    node.docking_transition_motion = (-0.12, 0.0, -0.3)
    assert not MODULE.ElderCareNavigationExecutor.update_docking_transition(node, now[0])
    assert node.docking_capture_bias == (0.04, 0.01, 0.03)
    assert node.docking_bias_motion == (0.12, 0.0, 0.3)
    assert node.docking_drive_bias == pytest.approx((0.04, 0.01, 0.0))
    assert commands == [(0.0, 0.0, 0.0)] and not finished


@pytest.mark.parametrize(
    'mode', [NavigationGoal.DIRECT, NavigationGoal.RETREAT, NavigationGoal.GRASP_ADJUST]
)
def test_path_braking_measurement_does_not_change_other_navigation_modes(mode):
    node, now, commands, finished = path_braking_node(mode)
    assert not MODULE.ElderCareNavigationExecutor.update_docking_transition(node, now[0])
    assert node.docking_transition_pose is not None and node.retreat_braking
    assert commands == [] and not finished


def test_path_braking_measurement_is_opt_in_only():
    node, now, commands, finished = path_braking_node()
    node.require_physical_stop = False
    assert not MODULE.ElderCareNavigationExecutor.update_docking_transition(node, now[0])
    assert commands == [] and not finished


def test_braking_calibration_is_learned_only_after_original_continuous_stop():
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    key = MODULE.docking_calibration_key(valid_goal())
    node.docking_calibration_key = key
    node.docking_calibrations = {}
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    node.docking_capture_motion = (0.08, 0.0, 0.0)
    node.latest_odometry.pose.pose.position.x = 0.51
    node.latest_odometry.twist.twist.linear.x = 0.03
    now[0] = 1.4
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert node.docking_calibrations == {} and not finished
    node.latest_odometry.twist.twist.linear.x = 0.0
    now[0] = 1.5
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert node.docking_calibrations == {}
    now[0] = 1.9
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert key in node.docking_calibrations
    assert node.docking_calibrations[key][0] == pytest.approx((0.04, 0.0, 0.0))
    assert node.docking_calibrations[key][1] == (0.08, 0.0, 0.0)
    assert not finished


@pytest.mark.parametrize(
    'previous, expected',
    [
        ((0.12, 0.0, 0.0), (0.08, 0.0, 0.0)),
        ((-0.12, 0.0, 0.0), None),
        ((0.0, 0.08, 0.0), None),
        ((0.0, 0.0, 0.10), None),
    ],
)
def test_settling_pulse_is_same_direction_and_reduces_goal_error(previous, expected):
    current = valid_goal().pose.pose
    goal = valid_goal().pose.pose
    goal.position.x = 0.04
    result = MODULE.settling_recovery_command(
        current, goal, previous, (0.08, 0.06, 0.10), (0.05, 0.08), 0.16
    )
    assert result == expected


@pytest.mark.parametrize('distance, heading', [(0.051, 0.0), (0.04, 0.081), (0.004, 0.0)])
def test_settling_pulse_never_leaves_goal_band_or_overshoots_small_remaining_error(
    distance, heading
):
    current = valid_goal().pose.pose
    goal = valid_goal().pose.pose
    goal.position.x = distance
    goal.orientation.z, goal.orientation.w = math.sin(heading / 2), math.cos(heading / 2)
    assert (
        MODULE.settling_recovery_command(
            current, goal, (0.12, 0.0, 0.0), (0.08, 0.06, 0.10), (0.05, 0.08), 0.16
        )
        is None
    )


def test_persistent_sway_recovery_has_deadline_and_does_not_finish_without_original_stop():
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    node.docking_goal.pose.position.x = 0.51
    node.docking_captured = True
    node.docking_capture_since = 0.0
    node.last_motion_command = (0.08, 0.0, 0.0)
    node.latest_odometry.twist.twist.linear.y = 0.025
    node.publish_status = lambda *_: None
    now[0] = 5.1
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert node.docking_recovery_active
    assert commands[-1] == (0.08, 0.0, 0.0)
    assert node.docking_recovery_attempts == 1
    assert not finished
    now[0] = 5.3
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert commands[-1] == (0.0, 0.0, 0.0)
    assert not node.docking_recovery_active and not finished
    now[0] = 5.5
    node.latest_odometry.twist.twist.linear.y = 0.0
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert not finished
    now[0] = 5.9
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert finished[-1][1] == NavigationStatus.SUCCEEDED


@pytest.mark.parametrize('attempts, speed', [(3, 0.025), (0, 0.07)])
def test_sway_recovery_is_bounded_and_rejects_large_motion(attempts, speed):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    node.docking_goal.pose.position.x = 0.51
    node.docking_captured = True
    node.docking_capture_since = 0.0
    node.docking_recovery_attempts = attempts
    node.last_motion_command = (0.08, 0.0, 0.0)
    node.latest_odometry.twist.twist.linear.y = speed
    now[0] = 10.0
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert commands[-1] == (0.0, 0.0, 0.0)
    assert not getattr(node, 'docking_recovery_active', False)
    assert not finished


@pytest.mark.parametrize(
    'requested, allowed',
    [((0.08, 0.0, 0.0), True), ((-0.08, 0.0, 0.0), False), ((0.0, 0.06, 0.0), False)],
)
def test_settling_resume_keeps_reversal_and_axis_switch_stop_gate(monkeypatch, requested, allowed):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    odometry = Odometry()
    odometry.twist.twist.linear.y = 0.025
    normal, precision = [], []
    node = SimpleNamespace(
        execution_clock=SimpleNamespace(paused=False, now=lambda: 10.0),
        command_mode='stop',
        active_docking_mode=NavigationGoal.RETREAT,
        docking_goal=valid_goal().pose,
        last_motion_command=(0.08, 0.0, 0.0),
        retreat_braking=True,
        retreat_transition_stable_since=None,
        docking_recovery_active=True,
        latest_odometry=odometry,
        latest_odometry_at=100.0,
        docking_stable_linear_speed=0.02,
        docking_stable_angular_speed=0.05,
        docking_stable_seconds=1.5,
        grasp_adjust_active=False,
        command_mode_for=MODULE.ElderCareNavigationExecutor.command_mode_for,
        command_publisher=SimpleNamespace(publish=normal.append),
        precision_command_publisher=SimpleNamespace(publish=precision.append),
    )
    result = MODULE.ElderCareNavigationExecutor.publish_command(node, requested)
    assert result == (requested if allowed else (0.0, 0.0, 0.0))
    assert normal[-1].linear.x == normal[-1].linear.y == normal[-1].angular.z == 0.0
    assert (precision[-1].linear.x, precision[-1].linear.y, precision[-1].angular.z) == result
    MODULE.ElderCareNavigationExecutor.publish_command(node, (0.0, 0.0, 0.0))
    assert precision[-1].linear.x == precision[-1].linear.y == precision[-1].angular.z == 0.0


@pytest.mark.parametrize(
    'translation, expected',
    [
        ((-0.4, -0.08), (-0.10, -0.06, 0.0)),
        ((0.01, 0.3), (0.0, 0.06, 0.0)),
        ((0.4, 0.08), (0.10, 0.06, 0.0)),
        ((-0.07, 0.15), (-0.08, 0.06, 0.0)),
        ((0.0, 0.11), (0.0, 0.06, 0.0)),
        ((0.05, 0.0), (0.0, 0.0, 0.0)),
    ],
)
def test_retreat_corrects_cross_track_error_during_axial_motion(translation, expected):
    current = valid_goal().pose.pose
    target = valid_goal().pose.pose
    target.position.x, target.position.y = translation
    values, reached = MODULE.retreat_docking_command(
        current, target, (0.2, 0.12, 0.5), (0.1, 0.25), (0.08, 0.06, 0.1)
    )
    assert values == pytest.approx(expected)
    assert reached == (translation == (0.05, 0.0))


def test_retreat_slows_before_capture_without_lowering_original_gait_minimum():
    current = valid_goal().pose.pose
    target = valid_goal().pose.pose
    target.position.x = -0.12
    values, reached = MODULE.retreat_docking_command(
        current, target, (0.25, 0.12, 0.5), (0.1, 0.25), (0.08, 0.06, 0.1)
    )
    assert values == pytest.approx((-0.10, 0.0, 0.0))
    assert not reached
    target.position.x = -0.09
    values, reached = MODULE.retreat_docking_command(
        current, target, (0.25, 0.12, 0.5), (0.1, 0.25), (0.08, 0.06, 0.1)
    )
    assert values == (0.0, 0.0, 0.0)
    assert reached


def test_box_retreat_corrects_measured_cross_track_error_before_axis_switch():
    current = valid_goal().pose.pose
    target = valid_goal().pose.pose
    current.position.x, current.position.y = 0.7112899422645569, -1.9207501411437988
    heading = -2.895
    current.orientation.z, current.orientation.w = math.sin(heading / 2.0), math.cos(heading / 2.0)
    target_heading = -math.pi + 0.4
    target.position.x = 0.10 - 0.70 * math.cos(target_heading)
    target.position.y = -2.062501 - 0.70 * math.sin(target_heading)
    target.orientation.z, target.orientation.w = (
        math.sin(target_heading / 2.0),
        math.cos(target_heading / 2.0),
    )
    values, reached = MODULE.retreat_docking_command(
        current, target, (0.25, 0.12, 0.5), (0.1, 0.25), (0.08, 0.06, 0.1)
    )
    assert not reached
    assert -0.25 <= values[0] <= -0.08
    assert -0.12 <= values[1] <= -0.06
    assert 0.0 < values[2] <= 0.5


def test_loaded_retreat_can_correct_the_observed_box_sideways_and_heading_drift():
    current = valid_goal().pose.pose
    target = valid_goal().pose.pose
    current.position.x, current.position.y = 0.22, -2.29
    current.orientation.z, current.orientation.w = math.sin(2.93 / 2), math.cos(2.93 / 2)
    target.position.x, target.position.y = 0.70, -2.11
    target.orientation.z, target.orientation.w = math.sin(3.106 / 2), math.cos(3.106 / 2)
    values, reached = MODULE.retreat_docking_command(
        current,
        target,
        (0.4, 0.3, 0.6),
        (0.1, 0.25),
        (0.08, 0.06, 0.15),
        maximums=(0.25, 0.30, 0.60),
        yaw_gain=3.0,
    )
    assert not reached
    assert values[0] < 0 and values[1] < -0.20 and values[2] > 0.4


@pytest.mark.parametrize(
    'previous, requested, expected',
    [
        ((-0.2, 0.0, 0.0), (0.2, 0.0, 0.0), True),
        ((-0.2, 0.0, 0.0), (0.0, 0.12, 0.0), True),
        ((0.0, -0.12, 0.0), (0.0, 0.12, 0.0), True),
        ((0.0, 0.0, 0.1), (0.0, 0.0, -0.1), True),
        ((0.0, 0.0, 0.1), (-0.2, 0.0, 0.0), True),
        ((-0.2, 0.0, 0.0), (0.0, 0.0, 0.1), True),
        ((-0.2, 0.0, 0.0), (-0.08, 0.0, 0.0), False),
        ((0.0, 0.0, 0.0), (-0.2, 0.0, 0.0), False),
    ],
)
def test_retreat_direction_or_axis_changes_require_braking(previous, requested, expected):
    assert MODULE.retreat_requires_braking(previous, requested) is expected


@pytest.mark.parametrize(
    'mode', [NavigationGoal.RETREAT, NavigationGoal.DIRECT, NavigationGoal.TARGET]
)
def test_docking_reversal_waits_for_continuous_fresh_measured_stop(monkeypatch, mode):
    clock = SimpleNamespace(value=0.0)
    odometry = Odometry()
    odometry.twist.twist.linear.x = 0.1
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    node = SimpleNamespace(
        execution_clock=SimpleNamespace(paused=False, now=lambda: clock.value),
        command_mode='move',
        active_docking_mode=mode,
        docking_goal=valid_goal().pose,
        last_motion_command=(-0.2, 0.0, 0.0),
        latest_odometry=odometry,
        latest_odometry_at=100.0,
        docking_stable_linear_speed=0.02,
        docking_stable_angular_speed=0.05,
        docking_stable_seconds=0.5,
        grasp_adjust_active=False,
        command_mode_for=MODULE.ElderCareNavigationExecutor.command_mode_for,
        command_publisher=SimpleNamespace(publish=lambda message: None),
    )

    def publish():
        return MODULE.ElderCareNavigationExecutor.publish_command(node, (0.1, 0.0, 0.0))

    assert publish() == (0.0, 0.0, 0.0)
    clock.value = 1.0
    assert publish() == (0.0, 0.0, 0.0)
    odometry.twist.twist.linear.x = 0.0
    clock.value = 2.0
    assert publish() == (0.0, 0.0, 0.0)
    node.latest_odometry_at = 98.0
    clock.value = 2.6
    assert publish() == (0.0, 0.0, 0.0)
    node.latest_odometry_at = 100.0
    clock.value = 3.0
    assert publish() == (0.0, 0.0, 0.0)
    odometry.twist.twist.linear.x = 0.04
    clock.value = 3.2
    assert publish() == (0.0, 0.0, 0.0)
    odometry.twist.twist.linear.x = 0.0
    clock.value = 4.0
    assert publish() == (0.0, 0.0, 0.0)
    clock.value = 4.6
    assert publish() == (0.1, 0.0, 0.0)
    assert not node.retreat_braking


def test_path_resume_does_not_wait_for_an_unconditional_gait_timer():
    clock = SimpleNamespace(value=1.0)
    node = SimpleNamespace(
        execution_clock=SimpleNamespace(paused=False, now=lambda: clock.value),
        command_mode='move',
        docking_goal=None,
        active_docking_mode=NavigationGoal.TARGET,
        last_motion_command=(0.08, 0.0, 0.0),
        command_mode_for=MODULE.ElderCareNavigationExecutor.command_mode_for,
        command_publisher=Mock(),
    )
    assert MODULE.ElderCareNavigationExecutor.publish_command(node, (0.0, 0.0, 0.0)) == (
        0.0,
        0.0,
        0.0,
    )
    clock.value = 1.01
    assert MODULE.ElderCareNavigationExecutor.publish_command(node, (0.08, 0.0, 0.0)) == (
        0.08,
        0.0,
        0.0,
    )


def test_physical_path_corner_uses_available_turn_rate_instead_of_linear_heading_slowdown():
    current = valid_goal().pose.pose
    target = valid_goal().pose
    angle, distance = 0.6, 0.4
    target.pose.position.x, target.pose.position.y = (
        distance * math.cos(angle),
        distance * math.sin(angle),
    )
    values, _, reached = MODULE.path_follow_command(
        current,
        [target],
        0,
        0.4,
        (0.25, 0.12, 0.5),
        0.05,
        (0.08, 0.06, 0.1),
        heading_tolerance=0.8,
        stable_tracking=True,
    )
    assert not reached
    assert values[0] > 0.12
    assert math.hypot(*values[:2]) <= 0.5 * distance / (2 * math.sin(angle)) + 1e-9
    assert 0.0 < values[2] <= 0.5


def test_loaded_path_tracking_gain_increases_turn_and_speed_within_the_same_curve_bound():
    current = valid_goal().pose.pose
    target = valid_goal().pose
    angle, distance = 0.3, 0.5
    target.pose.position.x = distance * math.cos(angle)
    target.pose.position.y = distance * math.sin(angle)
    commands = []
    for gain in (1.25, 2.0):
        values, _, reached = MODULE.path_follow_command(
            current,
            [target],
            0,
            0.35,
            (0.4, 0.5, 1.0),
            0.05,
            (0.08, 0.06, 0.15),
            stable_tracking=True,
            tracking_yaw_gain=gain,
        )
        assert not reached
        assert math.hypot(*values[:2]) <= values[2] * distance / (2 * math.sin(angle)) + 1e-9
        commands.append(values)
    assert commands[1][0] > commands[0][0]
    assert commands[1][2] > commands[0][2]


def test_docking_decision_filters_sway_but_keeps_current_heading_and_raw_pose():
    samples = []
    for index in range(11):
        pose = Odometry().pose.pose
        pose.position.x = 0.47 + (0.04 if index % 2 == 0 else -0.04)
        pose.orientation.w = 1.0
        samples.append((index / 10.0, pose))
    current = Odometry().pose.pose
    current.position.x = 0.51
    current.orientation.z, current.orientation.w = math.sin(0.04), math.cos(0.04)
    decision, averaged = MODULE.mean_docking_pose(samples, current)
    assert averaged is True
    assert 0.46 < decision.position.x < 0.48
    assert current.position.x == 0.51
    assert decision.orientation == current.orientation


def test_short_or_missing_docking_history_never_creates_a_fake_pose():
    current = Odometry().pose.pose
    current.position.x = 0.12
    for samples in ([], [(1.0, current)], [(1.0, current), (1.2, current)]):
        decision, averaged = MODULE.mean_docking_pose(samples, current)
        assert decision.position.x == 0.12
        assert averaged is False


def docking_node_at_valid_but_outside_internal_capture():
    odometry = Odometry()
    odometry.pose.pose.position.x = 0.47
    odometry.pose.pose.orientation.w = 1.0
    goal = valid_goal().pose
    goal.pose.position.x = 0.40
    samples = [(index / 10.0, odometry.pose.pose) for index in range(11)]
    now, commands, finished = [1.0], [], []
    node = SimpleNamespace(
        latest_odometry=odometry,
        latest_odometry_at=MODULE.time.monotonic(),
        docking_goal=goal,
        docking_pose_samples=samples,
        docking_started_at=0.0,
        docking_timeout=90.0,
        current_request_id=7,
        execution_clock=SimpleNamespace(now=lambda: now[0]),
        active_docking_tolerances=(0.08, 0.10),
        docking_captured=False,
        docking_limits=(0.2, 0.12, 0.5),
        gait_minimums=(0.08, 0.06, 0.1),
        docking_stable_linear_speed=0.02,
        docking_stable_angular_speed=0.04,
        docking_stable_since=0.0,
        docking_stable_seconds=0.3,
        publish_command=commands.append,
        finish=lambda *args: finished.append(args),
    )
    return node, now, commands, finished


@pytest.mark.parametrize('precision', [False, True])
@pytest.mark.parametrize('invalid', ['stale', 'state', 'hardware'])
def test_final_docking_and_precision_brake_when_physical_control_is_unavailable(
    monkeypatch, precision, invalid
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.latest_odometry_at = now[0]
    node.require_physical_stop = True
    node.latest_control_at = now[0]
    node.latest_control = stopped_physical_control()
    node.grasp_adjust_active = precision
    node.docking_stable_since = 0.5
    if invalid == 'stale':
        node.latest_control_at -= 0.5
    elif invalid == 'state':
        node.latest_control['state'] = 'ready'
    else:
        node.latest_control['hardware_ready'] = False
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert commands == [(0.0, 0.0, 0.0)]
    assert node.docking_stable_since == 0.0
    assert not node.docking_captured and not finished


def test_final_docking_requires_continuous_full_physical_stop_before_success(monkeypatch):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.latest_control = dict(stopped_physical_control(), root_speed_mps=0.037)
    node.physical_stop_since = None
    node.docking_stable_seconds = 1.5
    node.latest_control_at = node.latest_odometry_at = now[0]
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert node.docking_captured and commands[-1] == (0.0, 0.0, 0.0)
    assert node.docking_stable_since == 0.0 and not finished
    now[0] = 2.0
    node.latest_control = stopped_physical_control()
    node.physical_stop_since = 2.0
    node.latest_control_at = node.latest_odometry_at = now[0]
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    now[0] = 3.49
    node.latest_control_at = node.latest_odometry_at = now[0]
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert not finished
    now[0] = 3.5
    node.latest_control_at = node.latest_odometry_at = now[0]
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert finished[-1][1] == NavigationStatus.SUCCEEDED


@pytest.mark.parametrize(
    'mode', [NavigationGoal.RETREAT, NavigationGoal.DIRECT, NavigationGoal.TARGET]
)
def test_stationary_valid_raw_pose_is_not_driven_out_by_the_narrow_average_capture_band(mode):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    node.active_docking_mode = mode
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    if mode == NavigationGoal.RETREAT:
        assert finished[-1][1] == NavigationStatus.SUCCEEDED
        assert commands[-1] == (0.0, 0.0, 0.0)
        return
    assert node.docking_captured
    assert commands[-1] == (0.0, 0.0, 0.0)
    assert not finished
    now[0] = 1.4
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert finished[-1][1] == NavigationStatus.SUCCEEDED


@pytest.mark.parametrize('mode', [NavigationGoal.DIRECT, NavigationGoal.TARGET])
def test_moving_raw_pose_does_not_override_filtered_position_capture(mode):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    node.active_docking_mode = mode
    averaged_pose = Odometry().pose.pose
    averaged_pose.orientation.w = 1.0
    averaged_pose.position.x = 0.51
    node.docking_pose_samples = [(index / 10.0, averaged_pose) for index in range(11)]
    node.latest_odometry.twist.twist.linear.x = 0.03
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert not node.docking_captured
    assert commands[-1][0] < 0.0
    assert node.docking_stable_since == 0.0
    assert not finished


@pytest.mark.parametrize('heading', [0.0, math.pi / 2.0, -math.pi / 2.0, math.pi])
@pytest.mark.parametrize(
    'forward,lateral,expected',
    [
        (0.08, 0.07, (0.12, 0.08, 0.1)),
        (-0.08, -0.07, (0.0, 0.0, 0.1)),
        (0.02, 0.02, (0.0, 0.0, 0.1)),
        (0.08, -0.07, (0.12, 0.0, 0.1)),
    ],
)
def test_actual_docking_guard_blocks_only_wrong_direction_or_in_band_translation(
    heading, forward, lateral, expected
):
    current = Odometry().pose.pose
    current.orientation.z = math.sin(heading / 2.0)
    current.orientation.w = math.cos(heading / 2.0)
    goal = Odometry().pose.pose
    goal.position.x = math.cos(heading) * forward - math.sin(heading) * lateral
    goal.position.y = math.sin(heading) * forward + math.cos(heading) * lateral
    assert MODULE.guard_docking_translation(current, goal, (0.12, 0.08, 0.1), 0.05) == expected


@pytest.mark.parametrize(
    'physical,mode,offset,guarded',
    [
        (True, NavigationGoal.DIRECT, 0.03, True),
        (True, NavigationGoal.TARGET, 0.03, True),
        (False, NavigationGoal.DIRECT, 0.03, False),
        (True, NavigationGoal.TRANSIT, 0.06, False),
        (True, NavigationGoal.DIRECT, 0.21, False),
    ],
)
def test_physical_final_guard_prevents_filtered_forward_overshoot_without_claiming_capture(
    monkeypatch, physical, mode, offset, guarded
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = physical
    node.active_docking_mode = mode
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.latest_control = dict(stopped_physical_control(), root_speed_mps=0.08)
    node.latest_odometry.twist.twist.linear.x = 0.08
    node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x + offset
    node.latest_odometry.pose.pose.orientation.z = math.sin(0.15 / 2.0)
    node.latest_odometry.pose.pose.orientation.w = math.cos(0.15 / 2.0)
    lagged = Odometry().pose.pose
    lagged.orientation.w = 1.0
    lagged.position.x = node.docking_goal.pose.position.x - 0.12
    node.docking_pose_samples = [(index / 10.0, lagged) for index in range(11)]
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert (commands[-1][0] == 0.0) is guarded
    assert not node.docking_captured and not finished


@pytest.mark.parametrize('axis', ['x', 'y'])
@pytest.mark.parametrize('direction', [-1.0, 1.0])
def test_measured_braking_uses_actual_world_motion_and_retains_actual_yaw_gate(axis, direction):
    current = Odometry().pose.pose
    current.orientation.w = 1.0
    setattr(current.position, axis, direction * 0.035)
    previous = Odometry().pose.pose
    previous.orientation.w = 1.0
    setattr(previous.position, axis, direction * 0.055)
    goal = valid_goal().pose.pose
    samples = [(0.0, previous), (0.15, current)]
    assert MODULE.measured_braking_capture(samples, current, goal, (0.0125, 0.04))
    current.orientation.z = math.sin(0.041 / 2.0)
    current.orientation.w = math.cos(0.041 / 2.0)
    assert not MODULE.measured_braking_capture(samples, current, goal, (0.0125, 0.04))


@pytest.mark.parametrize('heading', [0.0, math.pi - 0.04, -math.pi + 0.04])
@pytest.mark.parametrize('direction', [-1.0, 1.0])
def test_measured_braking_anticipates_turn_stop_in_both_directions_across_yaw_wrap(
    heading, direction
):
    goal = valid_goal().pose.pose
    previous = copy.deepcopy(goal)
    current = copy.deepcopy(goal)
    for pose, yaw in (
        (goal, heading),
        (previous, heading + direction * 0.19),
        (current, heading + direction * 0.13),
    ):
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    assert MODULE.measured_braking_capture(
        [(0.0, previous), (0.15, current)], current, goal, (0.025, 0.03)
    )
    yaw = heading + direction * 0.07
    previous.orientation.z, previous.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    assert not MODULE.measured_braking_capture(
        [(0.0, previous), (0.15, current)], current, goal, (0.025, 0.03)
    )


@pytest.mark.parametrize(
    'invalid', ['insufficient', 'short_span', 'backward_clock', 'away', 'nan', 'too_far']
)
def test_measured_braking_rejects_unobserved_or_non_improving_motion(invalid):
    current = Odometry().pose.pose
    current.orientation.w = 1.0
    current.position.x = 0.035
    previous = Odometry().pose.pose
    previous.orientation.w = 1.0
    previous.position.x = 0.055
    samples = [(0.0, previous), (0.15, current)]
    if invalid == 'insufficient':
        samples = samples[-1:]
    elif invalid == 'short_span':
        samples[-1] = (0.09, current)
    elif invalid == 'backward_clock':
        samples[-1] = (-0.15, current)
    elif invalid == 'away':
        previous.position.x = 0.015
    elif invalid == 'nan':
        previous.position.x = float('nan')
    else:
        current.position.x = 0.20
        previous.position.x = 0.40
    assert not MODULE.measured_braking_capture(
        samples, current, valid_goal().pose.pose, (0.0125, 0.04)
    )


@pytest.mark.parametrize('residual,succeeds', [(0.02, True), (0.035, False)])
def test_predictive_brake_cannot_finish_before_actual_original_stop_and_position(
    monkeypatch, residual, succeeds
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.active_docking_mode = NavigationGoal.DIRECT
    node.active_docking_tolerances = (0.025, 0.04)
    node.command_mode = 'move'
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.latest_control = dict(stopped_physical_control(), standing=False, root_speed_mps=0.10)
    node.physical_stop_since = None
    node.docking_stable_seconds = 1.5
    node.latest_odometry.twist.twist.linear.x = -0.10
    node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x + 0.035
    previous = Odometry().pose.pose
    previous.orientation.w = 1.0
    previous.position.x = node.docking_goal.pose.position.x + 0.055
    node.docking_pose_samples = [
        (now[0] - 0.15, previous),
        (now[0], node.latest_odometry.pose.pose),
    ]
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert node.docking_captured and commands[-1] == (0.0, 0.0, 0.0) and not finished
    node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x + residual
    node.latest_odometry.twist.twist.linear.x = 0.0
    node.latest_control = stopped_physical_control()
    node.physical_stop_since = now[0]
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    now[0] += 1.49
    node.latest_control_at = node.latest_odometry_at = now[0]
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert not finished
    now[0] += 0.01
    node.latest_control_at = node.latest_odometry_at = now[0]
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert bool(finished) is succeeds
    if succeeds:
        assert finished[-1][1] == NavigationStatus.SUCCEEDED
    else:
        assert not node.docking_captured


@pytest.mark.parametrize(
    'mode', [NavigationGoal.DIRECT, NavigationGoal.TARGET, NavigationGoal.TRANSIT]
)
@pytest.mark.parametrize('direction', [-1.0, 1.0])
def test_measured_stop_compensation_cannot_also_apply_predictive_braking(
    monkeypatch, mode, direction
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.active_docking_mode = mode
    node.active_docking_tolerances = (0.025, 0.04)
    node.command_mode = 'move'
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.latest_control = dict(stopped_physical_control(), standing=False, root_speed_mps=0.10)
    node.physical_stop_since = None
    node.docking_capture_bias = node.docking_drive_bias = (-direction * 0.04, 0.0, 0.0)
    node.docking_bias_motion = (direction * 0.10, 0.0, 0.0)
    capture_goal = MODULE.docking_capture_goal(node.docking_goal.pose, node.docking_drive_bias)
    node.latest_odometry.pose.pose.position.x = capture_goal.position.x - direction * 0.035
    node.latest_odometry.twist.twist.linear.x = direction * 0.10
    previous = copy.deepcopy(node.latest_odometry.pose.pose)
    previous.position.x -= direction * 0.020
    node.docking_pose_samples = [
        (now[0] - 0.15, previous),
        (now[0], node.latest_odometry.pose.pose),
    ]
    assert MODULE.measured_braking_capture(
        node.docking_pose_samples, node.latest_odometry.pose.pose, capture_goal, (0.0125, 0.02)
    )
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert not node.docking_captured and not finished
    assert commands[-1][0] * direction > 0.0
    node.latest_odometry.pose.pose.position.x = capture_goal.position.x
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert node.docking_captured and commands[-1] == (0.0, 0.0, 0.0) and not finished


@pytest.mark.parametrize(
    'physical,mode,limited',
    [
        (True, NavigationGoal.DIRECT, True),
        (False, NavigationGoal.DIRECT, False),
        (True, NavigationGoal.TARGET, False),
        (True, NavigationGoal.TRANSIT, False),
    ],
)
@pytest.mark.parametrize('heading_error', [0.0, 0.40])
def test_physical_direct_uses_existing_near_field_limits_before_braking(
    monkeypatch, physical, mode, limited, heading_error
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = physical
    node.active_docking_mode = mode
    node.latest_control = dict(stopped_physical_control(), standing=False, root_speed_mps=0.1)
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.physical_stop_since = None
    node.command_mode = 'move'
    node.docking_pose_samples = []
    node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x - 0.4
    node.latest_odometry.pose.pose.orientation.z = math.sin(heading_error / 2)
    node.latest_odometry.pose.pose.orientation.w = math.cos(heading_error / 2)
    node.docking_limits = (0.25, 0.12, 0.5)
    node.gait_minimums = (0.08, 0.06, 0.1)
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    limits = (0.12, 0.08, 0.25) if limited else node.docking_limits
    expected = MODULE.docking_command(
        node.latest_odometry.pose.pose,
        node.docking_goal.pose,
        limits,
        node.active_docking_tolerances,
        node.gait_minimums,
    )[0]
    assert commands == [expected] and not node.docking_captured and not finished
    assert node.docking_limits == (0.25, 0.12, 0.5)


@pytest.mark.parametrize(
    'distance,configured,expected',
    [(0.4, 0.5, 0.25), (0.19, 0.5, 0.25), (0.4, 0.2, 0.2), (0.19, 0.2, 0.2)],
)
@pytest.mark.parametrize('heading_error', [-1.0, 1.0])
def test_physical_direct_preserves_near_field_turn_cap_and_lower_configured_limits(
    monkeypatch, distance, configured, expected, heading_error
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.active_docking_mode = NavigationGoal.DIRECT
    node.latest_control = dict(stopped_physical_control(), standing=False, root_speed_mps=0.1)
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.physical_stop_since = None
    node.command_mode = 'move'
    node.docking_pose_samples = []
    node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x - distance
    node.latest_odometry.pose.pose.orientation.z = math.sin(heading_error / 2.0)
    node.latest_odometry.pose.pose.orientation.w = math.cos(heading_error / 2.0)
    node.docking_limits = (0.25, 0.12, configured)
    node.gait_minimums = (0.08, 0.06, 0.1)
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert commands[-1][:2] == (0.0, 0.0) and abs(commands[-1][2]) == expected
    assert commands[-1][2] * heading_error < 0.0
    assert not node.docking_captured and not finished


def test_retreat_finishes_at_raw_goal_before_filtered_pose_overshoots():
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    node.active_docking_mode = NavigationGoal.RETREAT
    node.latest_odometry.pose.pose.position.x = 0.43
    node.latest_odometry.twist.twist.linear.x = -0.14
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert commands[-1] == (0.0, 0.0, 0.0)
    assert node.docking_stable_since == 0.0
    assert finished[-1][1] == NavigationStatus.SUCCEEDED


@pytest.mark.parametrize('invalid', [None, 'control_stale', 'not_ready', 'outside_goal'])
def test_loaded_retreat_continues_without_standing_but_requires_fresh_clearance(
    monkeypatch, invalid
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.active_docking_mode = NavigationGoal.RETREAT
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.latest_control = dict(stopped_physical_control(), standing=False, root_speed_mps=0.14)
    node.physical_stop_since = None
    node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x
    node.latest_odometry.twist.twist.linear.x = -0.14
    if invalid == 'control_stale':
        node.latest_control_at = now[0] - 0.5
    elif invalid == 'not_ready':
        node.latest_control['hardware_ready'] = False
    elif invalid == 'outside_goal':
        node.latest_odometry.pose.pose.position.x += 0.30
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert bool(finished) is (invalid is None)
    if finished:
        assert finished[-1][1] == NavigationStatus.SUCCEEDED


@pytest.mark.parametrize(
    'mode', [NavigationGoal.TARGET, NavigationGoal.TRANSIT, NavigationGoal.DIRECT]
)
@pytest.mark.parametrize(
    'offset,captured', [(0.03, True), (0.0399, True), (0.0401, False), (0.081, False)]
)
def test_physical_moving_capture_uses_original_inner_position_band_without_finishing(
    monkeypatch, mode, offset, captured
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.latest_odometry_at = node.latest_control_at = now[0]
    node.require_physical_stop = True
    node.active_docking_mode = mode
    node.latest_control = dict(stopped_physical_control(), standing=False, root_speed_mps=0.08)
    node.physical_stop_since = None
    node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x + offset
    node.latest_odometry.twist.twist.linear.x = -0.08
    lagged = Odometry().pose.pose
    lagged.orientation.w = 1.0
    lagged.position.x = 0.55
    node.docking_pose_samples = [(index / 10.0, lagged) for index in range(11)]
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert node.docking_captured is captured and not finished
    assert node.docking_stable_since == 0.0
    if captured:
        assert commands[-1] == (0.0, 0.0, 0.0)
        assert node.docking_capture_pose.position == node.latest_odometry.pose.pose.position


@pytest.mark.parametrize('residual,succeeds', [(0.02, True), (0.09, False)])
def test_physical_raw_capture_keeps_original_final_stopped_pose_validation(
    monkeypatch, residual, succeeds
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.latest_control = dict(stopped_physical_control(), standing=False, root_speed_mps=0.08)
    node.physical_stop_since = None
    node.active_docking_mode = NavigationGoal.TARGET
    node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x + 0.03
    node.latest_odometry.twist.twist.linear.x = -0.08
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert node.docking_captured and not finished
    node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x + residual
    node.latest_odometry.twist.twist.linear.x = 0.0
    node.latest_control = stopped_physical_control()
    node.physical_stop_since = now[0]
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    now[0] += node.docking_stable_seconds
    node.latest_control_at = node.latest_odometry_at = now[0]
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert bool(finished) is succeeds
    if succeeds:
        assert finished[-1][1] == NavigationStatus.SUCCEEDED
    else:
        assert not node.docking_captured and node.docking_goal.pose.position.x == 0.40


@pytest.mark.parametrize(
    'mode', [NavigationGoal.TARGET, NavigationGoal.TRANSIT, NavigationGoal.DIRECT]
)
@pytest.mark.parametrize('offset', [0.041, 0.081])
def test_physical_filtered_pose_cannot_falsely_mark_raw_pose_captured(monkeypatch, mode, offset):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.latest_control = dict(stopped_physical_control(), root_speed_mps=0.08)
    node.physical_stop_since = None
    node.active_docking_mode = mode
    node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x + offset
    node.latest_odometry.twist.twist.linear.x = -0.08
    lagged = Odometry().pose.pose
    lagged.orientation.w = 1.0
    lagged.position.x = node.docking_goal.pose.position.x
    node.docking_pose_samples = [(index / 10.0, lagged) for index in range(11)]
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert commands[-1] == (0.0, 0.0, 0.0)
    assert not node.docking_captured and not finished
    assert not hasattr(node, 'docking_capture_pose')
    assert node.docking_stable_since == 0.0


@pytest.mark.parametrize(
    'mode', [NavigationGoal.TARGET, NavigationGoal.TRANSIT, NavigationGoal.DIRECT]
)
@pytest.mark.parametrize('direction', [-1.0, 1.0])
def test_physical_docking_retains_measured_compensation_through_one_correction(
    monkeypatch, mode, direction
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.latest_control = dict(stopped_physical_control(), root_speed_mps=0.08)
    node.physical_stop_since = None
    node.active_docking_mode = mode
    node.active_docking_tolerances = (0.05, 0.08)
    node.docking_stable_seconds = 1.5
    node.docking_capture_bias = (direction * 0.04, 0.0, 0.0)
    node.docking_bias_motion = (-direction * 0.08, 0.0, 0.0)

    def feedback(offset, moving):
        node.latest_control_at = node.latest_odometry_at = now[0]
        node.latest_odometry.pose.pose.position.x = (
            node.docking_goal.pose.position.x + direction * offset
        )
        node.latest_odometry.twist.twist.linear.x = -direction * 0.08 if moving else 0.0
        node.docking_pose_samples = [
            (now[0] - 1.0 + index / 10.0, node.latest_odometry.pose.pose) for index in range(11)
        ]
        MODULE.ElderCareNavigationExecutor.update_docking(node)

    feedback(0.20, True)
    assert node.docking_drive_bias == pytest.approx(node.docking_capture_bias)
    now[0] += 0.1
    feedback(0.02, True)
    assert node.docking_drive_bias == pytest.approx(node.docking_capture_bias)
    assert not node.docking_captured and commands[-1][0] * direction < 0.0
    now[0] += 0.1
    feedback(-0.02, True)
    assert node.docking_captured and commands[-1] == (0.0, 0.0, 0.0) and not finished
    node.latest_control = stopped_physical_control()
    node.physical_stop_since = now[0]
    feedback(0.02, False)
    now[0] += 1.5
    feedback(0.02, False)
    assert finished[-1][1] == NavigationStatus.SUCCEEDED


@pytest.mark.parametrize(
    'mode', [NavigationGoal.TARGET, NavigationGoal.TRANSIT, NavigationGoal.DIRECT]
)
@pytest.mark.parametrize('direction', [-1.0, 1.0])
@pytest.mark.parametrize('offset', [0.02, 0.20])
def test_physical_reverse_correction_preserves_measured_stop_offset(
    monkeypatch, mode, direction, offset
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.latest_control = dict(stopped_physical_control(), root_speed_mps=0.08)
    node.physical_stop_since = None
    node.active_docking_mode = mode
    node.docking_capture_bias = (direction * 0.04, 0.0, 0.0)
    node.docking_bias_motion = (direction * 0.08, 0.0, 0.0)
    node.latest_odometry.pose.pose.position.x = (
        node.docking_goal.pose.position.x + direction * offset
    )
    node.latest_odometry.twist.twist.linear.x = -direction * 0.08
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert node.docking_drive_bias == pytest.approx(node.docking_capture_bias)
    assert not node.docking_captured and not finished
    assert commands[-1][0] * direction < 0.0


@pytest.mark.parametrize('measured', [(0.0, 0.0, 0.0), (0.12, 0.16, 0.0), (-0.12, -0.16, 0.0)])
def test_physical_measured_stop_offset_keeps_original_planar_cap(monkeypatch, measured):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.latest_control = dict(stopped_physical_control(), root_speed_mps=0.08)
    node.latest_odometry.twist.twist.linear.x = 0.08
    node.docking_capture_bias = measured
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert math.hypot(*node.docking_drive_bias[:2]) <= 0.06 + 1e-12
    distance = math.hypot(*measured[:2])
    scale = min(1.0, 0.06 / distance) if distance else 1.0
    assert node.docking_drive_bias[:2] == pytest.approx(
        tuple(value * scale for value in measured[:2])
    )
    assert not finished


@pytest.mark.parametrize(
    'mode', [NavigationGoal.TARGET, NavigationGoal.TRANSIT, NavigationGoal.DIRECT]
)
@pytest.mark.parametrize('direction', [-1.0, 1.0])
def test_physical_actual_bias_without_motion_metadata_stays_bounded(monkeypatch, mode, direction):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.latest_control = dict(stopped_physical_control(), root_speed_mps=0.08)
    node.physical_stop_since = None
    node.active_docking_mode = mode
    node.docking_capture_bias = (direction * 0.04, 0.0, 0.02)
    node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x - direction * 0.20
    node.latest_odometry.twist.twist.linear.x = direction * 0.08
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert node.docking_drive_bias == (direction * 0.04, 0.0, 0.0)
    assert node.docking_capture_bias == (direction * 0.04, 0.0, 0.02)
    assert commands[-1][0] * direction > 0.0 and not node.docking_captured and not finished


@pytest.mark.parametrize(
    'mode', [NavigationGoal.TARGET, NavigationGoal.TRANSIT, NavigationGoal.DIRECT]
)
@pytest.mark.parametrize('yaw', [-0.15, 0.15])
@pytest.mark.parametrize('inside_position', [False, True])
@pytest.mark.parametrize('stationary', [False, True])
def test_physical_docking_keeps_original_coupled_correction_outside_heading_band(
    monkeypatch, mode, yaw, inside_position, stationary
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.latest_control = dict(stopped_physical_control(), standing=False, root_speed_mps=0.08)
    node.physical_stop_since = None
    node.active_docking_mode = mode
    node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x + (
        0.07 if inside_position else 0.09
    )
    node.latest_odometry.pose.pose.orientation.z = math.sin(yaw / 2)
    node.latest_odometry.pose.pose.orientation.w = math.cos(yaw / 2)
    node.latest_odometry.twist.twist.linear.x = 0.0 if stationary else -0.08
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    if mode == NavigationGoal.TRANSIT and stationary and inside_position:
        assert node.docking_captured and commands[-1] == (0.0, 0.0, 0.0) and not finished
        return
    assert not finished and not node.docking_captured
    if mode == NavigationGoal.TRANSIT:
        assert commands[-1][2] == 0.0
    else:
        assert commands[-1][2] * yaw < 0.0
    assert commands[-1][0] < 0.0


@pytest.mark.parametrize(
    'mode', [NavigationGoal.TARGET, NavigationGoal.TRANSIT, NavigationGoal.DIRECT]
)
@pytest.mark.parametrize('yaw', [-0.06, 0.06])
def test_physical_docking_keeps_original_yaw_deadband_during_translation(monkeypatch, mode, yaw):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.latest_control = dict(stopped_physical_control(), standing=False, root_speed_mps=0.08)
    node.physical_stop_since = None
    node.active_docking_mode = mode
    node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x + 0.09
    node.latest_odometry.pose.pose.orientation.z = math.sin(yaw / 2)
    node.latest_odometry.pose.pose.orientation.w = math.cos(yaw / 2)
    node.latest_odometry.twist.twist.linear.x = -0.08
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert not finished and not node.docking_captured
    assert commands[-1][0] < 0.0
    if mode == NavigationGoal.TRANSIT:
        assert commands[-1][2] == 0.0
    else:
        assert commands[-1][2] * yaw < 0.0


@pytest.mark.parametrize('yaw', [-2.8, -0.15, 0.15, 2.8])
@pytest.mark.parametrize('offset', [0.0, 0.051])
def test_physical_transit_accepts_only_position_without_inventing_heading_goal(
    monkeypatch, yaw, offset
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.active_docking_mode = NavigationGoal.TRANSIT
    node.active_docking_tolerances = (0.05, 0.08)
    node.latest_control = stopped_physical_control()
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.physical_stop_since = now[0]
    node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x + offset
    node.latest_odometry.pose.pose.orientation.z = math.sin(yaw / 2.0)
    node.latest_odometry.pose.pose.orientation.w = math.cos(yaw / 2.0)
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    if offset > 0.05:
        assert not node.docking_captured and not finished
        assert commands[-1][2] == 0.0 and any(abs(value) > 0.0 for value in commands[-1][:2])
        return
    assert node.docking_captured and commands[-1] == (0.0, 0.0, 0.0) and not finished
    assert node.docking_goal.pose.orientation == node.latest_odometry.pose.pose.orientation
    now[0] += 1.5
    node.latest_control_at = node.latest_odometry_at = now[0]
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert finished[-1][1] == NavigationStatus.SUCCEEDED


@pytest.mark.parametrize('angular_bias', [-0.08, -0.05, 0.05, 0.08])
@pytest.mark.parametrize('moving', [False, True])
@pytest.mark.parametrize('outside_capture', [False, True])
def test_physical_transit_measured_braking_yaw_cannot_create_perpetual_turn(
    monkeypatch, angular_bias, moving, outside_capture
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.active_docking_mode = NavigationGoal.TRANSIT
    node.active_docking_tolerances = (0.05, 0.08)
    node.latest_control = dict(stopped_physical_control(), root_speed_mps=0.08)
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.physical_stop_since = None
    node.docking_capture_bias = (0.03, 0.0, angular_bias)
    node.docking_drive_bias = node.docking_capture_bias
    node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x + (
        0.09 if outside_capture else -0.03
    )
    node.latest_odometry.twist.twist.linear.x = 0.08 if moving else 0.0
    for heading in (-1.7, -0.6, 0.2, 2.0):
        node.latest_odometry.pose.pose.orientation.z = math.sin(heading / 2.0)
        node.latest_odometry.pose.pose.orientation.w = math.cos(heading / 2.0)
        MODULE.ElderCareNavigationExecutor.update_docking(node)
        assert commands[-1][2] == 0.0
        assert node.docking_captured is not outside_capture
        assert not finished
        assert node.docking_capture_bias == (0.03, 0.0, angular_bias)
        if outside_capture:
            assert any(abs(value) > 0.0 for value in commands[-1][:2])
        else:
            assert commands[-1] == (0.0, 0.0, 0.0)


@pytest.mark.parametrize(
    'mode', [NavigationGoal.TARGET, NavigationGoal.TRANSIT, NavigationGoal.DIRECT]
)
@pytest.mark.parametrize('direction', [-1.0, 1.0])
def test_stationary_valid_original_goal_is_not_displaced_by_measured_capture_bias(
    monkeypatch, mode, direction
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.active_docking_mode = mode
    node.active_docking_tolerances = (0.05, 0.08)
    node.docking_stable_seconds = 1.5
    node.latest_control = stopped_physical_control()
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.physical_stop_since = now[0]
    node.command_mode = 'stop'
    node.docking_capture_bias = node.docking_drive_bias = (direction * 0.06, 0.0, 0.0)
    node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x + direction * 0.04
    node.latest_odometry.twist.twist.linear.x = 0.0
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert node.docking_captured and commands[-1] == (0.0, 0.0, 0.0) and not finished
    assert node.docking_capture_bias == (direction * 0.06, 0.0, 0.0)
    now[0] += 1.49
    node.latest_control_at = node.latest_odometry_at = now[0]
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert not finished
    now[0] += 0.01
    node.latest_control_at = node.latest_odometry_at = now[0]
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert finished[-1][1] == NavigationStatus.SUCCEEDED


@pytest.mark.parametrize(
    'mode', [NavigationGoal.TARGET, NavigationGoal.TRANSIT, NavigationGoal.DIRECT]
)
@pytest.mark.parametrize('direction', [-1.0, 1.0])
def test_stationary_invalid_original_goal_does_not_wait_on_biased_capture_point(
    monkeypatch, mode, direction
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.active_docking_mode = mode
    node.active_docking_tolerances = (0.05, 0.08)
    node.latest_control = stopped_physical_control()
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.physical_stop_since = now[0] - 2.0
    node.command_mode = 'stop'
    node.docking_capture_bias = node.docking_drive_bias = (-direction * 0.06, 0.0, 0.0)
    node.latest_odometry.pose.pose.position.x = (
        node.docking_goal.pose.position.x + direction * 0.055
    )
    node.latest_odometry.twist.twist.linear.x = 0.0
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert not node.docking_captured and not finished
    assert commands[-1][0] * direction < 0.0
    assert node.docking_drive_bias == (0.0, 0.0, 0.0)
    assert node.docking_capture_bias == (-direction * 0.06, 0.0, 0.0)


@pytest.mark.parametrize(
    'mode', [NavigationGoal.TARGET, NavigationGoal.DIRECT, NavigationGoal.RETREAT]
)
@pytest.mark.parametrize('angular_bias', [-0.08, 0.08])
def test_nontransit_keeps_actual_heading_and_measured_yaw_compensation(
    monkeypatch, mode, angular_bias
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.active_docking_mode = mode
    node.latest_control = dict(stopped_physical_control(), root_speed_mps=0.08)
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.physical_stop_since = None
    node.docking_capture_bias = (0.0, 0.0, angular_bias)
    node.docking_drive_bias = node.docking_capture_bias
    node.docking_bias_motion = (0.0, 0.0, angular_bias)
    node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x
    node.latest_odometry.pose.pose.orientation.z = math.sin(angular_bias * 2.0)
    node.latest_odometry.pose.pose.orientation.w = math.cos(angular_bias * 2.0)
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert commands[-1][2] * angular_bias < 0.0
    assert not node.docking_captured and not finished


@pytest.mark.parametrize(
    'mode', [NavigationGoal.TARGET, NavigationGoal.TRANSIT, NavigationGoal.DIRECT]
)
@pytest.mark.parametrize('offset', [-0.11, 0.11])
@pytest.mark.parametrize('lateral', [False, True])
def test_physical_docking_uses_fresh_position_for_existing_near_goal_speed_limits(
    monkeypatch, mode, offset, lateral
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.latest_control = dict(stopped_physical_control(), root_speed_mps=0.08)
    node.physical_stop_since = None
    node.active_docking_mode = mode
    axis = 'y' if lateral else 'x'
    goal_value = getattr(node.docking_goal.pose.position, axis)
    setattr(node.latest_odometry.pose.pose.position, axis, goal_value + offset)
    if lateral:
        node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x
    node.latest_odometry.twist.twist.linear.x = -0.08
    lagged = Odometry().pose.pose
    lagged.orientation.w = 1.0
    lagged.position.x = node.docking_goal.pose.position.x
    setattr(lagged.position, axis, goal_value + math.copysign(0.4, offset))
    node.docking_pose_samples = [(index / 10.0, lagged) for index in range(11)]
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    limit = 0.08 if lateral else 0.12
    expected = (
        (0.0, -math.copysign(limit, offset), 0.0)
        if lateral
        else (-math.copysign(limit, offset), 0.0, 0.0)
    )
    assert commands[-1] == pytest.approx(expected)
    assert not node.docking_captured and not finished


def test_moving_retreat_hands_off_in_inner_band_without_waiting_for_stop_rollback():
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    node.active_docking_mode = NavigationGoal.RETREAT
    node.active_docking_tolerances = (0.10, 0.25)
    node.docking_goal.pose.position.x = 0.744
    node.latest_odometry.pose.pose.position.x = 0.663
    node.docking_pose_samples = []
    node.latest_odometry.twist.twist.linear.x = 0.10
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert commands[-1][0] > 0.0 and not node.docking_captured
    node.latest_odometry.pose.pose.position.x = 0.710
    now[0] = 1.1
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert commands[-1] == (0.0, 0.0, 0.0)
    assert finished[-1][1] == NavigationStatus.SUCCEEDED


def test_retreat_outside_clearance_keeps_moving_instead_of_finishing():
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    node.active_docking_mode = NavigationGoal.RETREAT
    node.latest_odometry.pose.pose.position.x = 0.51
    node.latest_odometry.twist.twist.linear.x = -0.14
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert any(abs(value) > 0.0 for value in commands[-1])
    assert not node.docking_captured
    assert not finished


def test_retreat_limits_preserve_lower_configured_limits():
    current = valid_goal().pose.pose
    target = valid_goal().pose.pose
    target.position.x = -1.0
    values, reached = MODULE.retreat_docking_command(
        current, target, (0.10, 0.07, 0.20), (0.05, 0.1), (0.08, 0.06, 0.1)
    )
    assert values == (-0.10, 0.0, 0.0)
    assert not reached


def test_raw_pose_that_leaves_the_nominal_goal_during_stop_still_fails_acceptance():
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    node.latest_odometry.pose.pose.position.x = 0.49
    now[0] = 1.4
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert not node.docking_captured
    assert not finished


def test_stop_compensation_is_bounded_and_preserves_the_original_goal():
    captured = Odometry().pose.pose
    stopped = Odometry().pose.pose
    captured.orientation.w = 1.0
    stopped.orientation.z, stopped.orientation.w = math.sin(0.2), math.cos(0.2)
    stopped.position.x, stopped.position.y = 0.5, 0.5
    bias = MODULE.docking_stop_bias(captured, stopped)
    assert math.hypot(*bias[:2]) == pytest.approx(0.06)
    assert bias[2] == pytest.approx(0.08)
    adjusted = MODULE.docking_capture_goal(captured, bias)
    assert math.hypot(adjusted.position.x, adjusted.position.y) == pytest.approx(0.06)
    assert captured.position.x == captured.position.y == 0.0
    assert captured.orientation.w == 1.0


def test_stop_rotation_learning_wraps_at_pi_instead_of_learning_a_full_turn():
    captured = Odometry().pose.pose
    stopped = Odometry().pose.pose
    before, after = math.pi - 0.01, -math.pi + 0.02
    captured.orientation.z, captured.orientation.w = math.sin(before / 2), math.cos(before / 2)
    stopped.orientation.z, stopped.orientation.w = math.sin(after / 2), math.cos(after / 2)
    assert MODULE.docking_stop_bias(captured, stopped)[2] == pytest.approx(0.03)


def test_internal_planar_capture_heading_remains_normalized_without_mutating_the_goal():
    goal = Odometry().pose.pose
    goal.orientation.x, goal.orientation.y, goal.orientation.z = 0.1, 0.2, 0.3
    goal.orientation.w = math.sqrt(0.86)
    heading = MODULE.yaw_from_quaternion(goal.orientation)
    capture = MODULE.docking_capture_goal(goal, (0.0, 0.0, 0.03))
    assert capture.orientation.x == capture.orientation.y == 0.0
    assert capture.orientation.z**2 + capture.orientation.w**2 == pytest.approx(1.0)
    assert MODULE.angle_difference(
        MODULE.yaw_from_quaternion(capture.orientation), heading - 0.03
    ) == pytest.approx(0.0)
    assert goal.orientation.x == 0.1 and goal.orientation.y == 0.2


def test_failed_braking_learns_physical_shift_without_accepting_the_missed_pose():
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    node.latest_odometry.twist.twist.linear.x = 0.0
    node.latest_odometry.pose.pose.position.x = 0.51
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    now[0] = 1.4
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert not finished
    assert node.docking_capture_bias[0] == pytest.approx(0.04)
    assert node.docking_goal.pose.position.x == 0.40
    assert node.docking_capture_pose.position.x == 0.47
    node.latest_odometry.pose.pose.position.x = 0.43
    node.latest_odometry.twist.twist.linear.x = -0.03
    now[0] = 1.5
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert node.docking_captured
    assert commands[-1] == (0.0, 0.0, 0.0)
    assert not finished


@pytest.mark.parametrize(
    'current,learned',
    [
        ((0.20, 0.0), (0.06, 0.0, 0.0)),
        ((-0.20, 0.0), (-0.06, 0.0, 0.0)),
        ((0.0, 0.20), (0.0, 0.06, 0.0)),
        ((0.0, -0.20), (0.0, -0.06, 0.0)),
        ((0.20, 0.20), (-0.04, 0.04, 0.0)),
    ],
)
def test_braking_compensation_preserves_measured_recoil_for_matching_motion(current, learned):
    goal = valid_goal().pose.pose
    pose = valid_goal().pose.pose
    pose.position.x, pose.position.y = current
    motion = (-current[0], -current[1], 0.0)
    bias = MODULE.docking_motion_bias(pose, goal, learned, (0.05, 0.08), motion)
    assert bias == pytest.approx(learned)
    assert math.hypot(*bias[:2]) <= 0.060000001
    capture = MODULE.docking_capture_goal(goal, bias)
    assert capture.position.x == pytest.approx(-learned[0])
    assert capture.position.y == pytest.approx(-learned[1])
    assert goal.position.x == goal.position.y == 0.0


def test_valid_position_is_not_displaced_by_learned_braking_offset():
    current = valid_goal().pose.pose
    goal = valid_goal().pose.pose
    current.position.x = 0.04
    current.orientation.z, current.orientation.w = math.sin(0.15), math.cos(0.15)
    bias = MODULE.docking_motion_bias(
        current, goal, (0.06, -0.03, 0.08), (0.05, 0.08), (-0.1, 0.0, -0.1)
    )
    assert bias[:2] == (0.0, 0.0)
    assert bias[2] == pytest.approx(0.08)
    current.orientation.z, current.orientation.w = 0.0, 1.0
    assert MODULE.docking_motion_bias(current, goal, (0.06, -0.03, 0.08), (0.05, 0.08)) == (
        0.0,
        0.0,
        0.0,
    )


def test_capture_bias_cannot_move_capture_goal_behind_current_pose():
    current = valid_goal().pose.pose
    goal = valid_goal().pose.pose
    current.position.x = -0.051
    bias = MODULE.docking_motion_bias(
        current, goal, (0.06, 0.0, 0.0), (0.05, 0.08), (0.1, 0.0, 0.0)
    )
    capture = MODULE.docking_capture_goal(goal, bias)
    assert current.position.x < capture.position.x < goal.position.x
    assert capture.position.x - current.position.x == pytest.approx(0.025)


@pytest.mark.parametrize('motion', [(0.0, 0.0, 0.0), (0.1, 0.0, 0.1), (0.0, 0.1, 0.1)])
def test_unqualified_or_reversed_braking_history_is_not_reused(motion):
    current = valid_goal().pose.pose
    goal = valid_goal().pose.pose
    current.position.x = 0.2
    current.orientation.z, current.orientation.w = math.sin(0.15), math.cos(0.15)
    assert MODULE.docking_motion_bias(current, goal, (0.05, -0.02, 0.03), (0.05, 0.08), motion) == (
        0.0,
        0.0,
        0.0,
    )


def test_milk_repeated_positive_recoil_requires_later_backward_braking():
    current = valid_goal().pose.pose
    goal = valid_goal().pose.pose
    current.position.x, current.position.y = 0.537, 2.034
    goal.position.x, goal.position.y = 0.4, 2.05
    bias = MODULE.docking_motion_bias(
        current, goal, (0.0467, -0.024, 0.004), (0.08, 0.1), (-0.08, 0.0, 0.0)
    )
    capture = MODULE.docking_capture_goal(goal, bias)
    assert capture.position.x == pytest.approx(0.3533)
    assert capture.position.y == pytest.approx(2.074)
    assert bias[2] == 0.0


def test_braking_history_records_capture_command_in_map_frame():
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    for pose in (node.latest_odometry.pose.pose, node.docking_goal.pose):
        pose.orientation.z, pose.orientation.w = math.sin(math.pi / 4.0), math.cos(math.pi / 4.0)
    node.last_motion_command = (-0.08, 0.02, -0.1)
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert node.docking_capture_motion == pytest.approx((-0.02, -0.08, -0.1))
    node.latest_odometry.twist.twist.linear.x = 0.0
    node.latest_odometry.pose.pose.position.x = 0.51
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    now[0] = 1.4
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert node.docking_bias_motion == pytest.approx((-0.02, -0.08, -0.1))
    assert not finished


@pytest.mark.parametrize('yaw', [-0.19, -0.10, 0.10, 0.19])
def test_heading_correction_has_no_outer_position_dead_zone(yaw):
    current = valid_goal().pose.pose
    goal = valid_goal().pose.pose
    goal.position.x = 0.3
    current.orientation.z, current.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
    command, reached = MODULE.docking_command(
        current, goal, (0.2, 0.12, 0.5), (0.05, 0.08), (0.08, 0.06, 0.1)
    )
    assert not reached
    assert command[0] > 0.0
    assert command[2] * yaw < 0.0


def test_zero_velocity_at_gait_turnaround_is_not_stationary_capture():
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    node.command_mode = 'move'
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert not node.docking_captured
    assert commands[-1][0] < 0.0
    assert not finished


def test_close_docking_caps_translation_and_rotation_without_changing_tolerances():
    current = valid_goal().pose.pose
    goal = valid_goal().pose.pose
    goal.position.x, goal.position.y = 0.14, 0.12
    goal.orientation.z, goal.orientation.w = math.sin(0.1), math.cos(0.1)
    command, reached = MODULE.docking_command(
        current, goal, (0.25, 0.12, 0.5), (0.05, 0.08), (0.08, 0.06, 0.1)
    )
    assert command == pytest.approx((0.12, 0.08, 0.25))
    assert not reached


def test_braking_bias_capture_keeps_the_actual_pose_not_the_lagging_average():
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    node.latest_odometry.pose.pose.position.x = 0.50
    node.latest_odometry.twist.twist.linear.x = 0.03
    node.docking_goal.pose.position.x = 0.46
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert node.docking_captured
    assert node.docking_capture_pose.position.x == 0.50
    assert node.latest_odometry.pose.pose.position.x == 0.50
    assert not finished


@pytest.mark.parametrize('distance', [0.01, 0.02, 0.03, 0.04])
def test_docking_corrects_heading_inside_position_capture(distance):
    current = Odometry().pose.pose
    current.orientation.z, current.orientation.w = math.sin(0.07), math.cos(0.07)
    target = Odometry().pose.pose
    target.position.x = distance
    target.orientation.w = 1.0
    command, reached = MODULE.docking_command(
        current, target, (0.20, 0.12, 0.50), (0.04, 0.05), (0.08, 0.06, 0.10)
    )
    assert reached is False
    assert command[0] == (0.0 if distance <= 0.02 else 0.08)
    assert command[1] == 0.0
    assert -0.50 <= command[2] <= -0.10


def test_box_turning_drift_also_requests_position_correction():
    current = valid_goal().pose.pose
    goal = valid_goal().pose.pose
    current.position.x, current.position.y = -0.1865001917, -2.1243038177
    current.orientation.z, current.orientation.w = math.sin(3.0395 / 2.0), math.cos(3.0395 / 2.0)
    goal.position.x, goal.position.y = 0.06, -2.062501
    goal.orientation.z, goal.orientation.w = 1.0, 0.0
    command, reached = MODULE.docking_command(
        current, goal, (0.25, 0.12, 0.5), (0.05, 0.08), (0.08, 0.06, 0.1)
    )
    assert not reached
    assert command[0] < 0.0 and command[2] > 0.0


@pytest.mark.parametrize(
    'previous,requested,expected',
    [
        ((0.1, 0.03, 0.1), (0.1, 0.03, -0.1), False),
        ((0.1, 0.03, 0.1), (0.1, -0.03, 0.1), False),
        ((0.1, 0.03, 0.1), (-0.1, -0.03, 0.1), True),
        ((0.1, 0.0, 0.0), (0.0, 0.1, 0.0), True),
        ((0.0, 0.0, 0.1), (0.0, 0.0, -0.1), True),
        ((0.1, 0.0, 0.1), (0.0, 0.0, 0.1), True),
        ((0.0, 0.0, 0.0), (0.1, 0.0, 0.0), False),
    ],
)
def test_heading_trim_does_not_stop_continuing_translation(previous, requested, expected):
    assert MODULE.docking_requires_braking(previous, requested) is expected


@pytest.mark.parametrize('heading', [0.0, 0.15, 0.3, 0.45])
def test_path_blending_keeps_nonzero_commands_inside_the_gait_operating_range(heading):
    current = Odometry().pose.pose
    current.orientation.w = 1.0
    point = Odometry().pose.pose
    point.position.x, point.position.y = 0.20 * math.cos(heading), 0.20 * math.sin(heading)
    point.orientation.w = 1.0
    commands, _, _ = MODULE.path_follow_command(
        current,
        [SimpleNamespace(pose=point)],
        0,
        0.15,
        (0.20, 0.12, 0.50),
        0.10,
        (0.08, 0.06, 0.10),
        0.5,
    )
    for value, minimum, maximum in zip(commands, (0.08, 0.06, 0.10), (0.20, 0.12, 0.50)):
        assert value == 0.0 or minimum <= abs(value) <= maximum


def test_small_path_lateral_error_does_not_request_an_entire_side_step():
    current = Odometry().pose.pose
    current.orientation.w = 1.0
    point = Odometry().pose.pose
    point.position.x, point.position.y, point.orientation.w = 0.2, 0.005, 1.0
    commands, _, _ = MODULE.path_follow_command(
        current,
        [SimpleNamespace(pose=point)],
        0,
        0.15,
        (0.20, 0.12, 0.50),
        0.10,
        (0.08, 0.06, 0.10),
        0.5,
    )
    assert commands[1:] == (0.0, 0.0)


@pytest.mark.parametrize(
    'position,yaw,succeeds',
    [(0.049, 0.079, True), (0.051, 0.0, False), (0.070, 0.0, False), (0.0, 0.081, False)],
)
def test_settled_docking_keeps_the_nominal_tolerances(position, yaw, succeeds):
    odometry = Odometry()
    odometry.pose.pose.position.x = position
    odometry.pose.pose.orientation.z = math.sin(yaw / 2.0)
    odometry.pose.pose.orientation.w = math.cos(yaw / 2.0)
    finished = []
    node = SimpleNamespace(
        docking_goal=valid_goal().pose,
        current_request_id=7,
        execution_clock=SimpleNamespace(now=lambda: 3.0),
        docking_started_at=0.0,
        docking_timeout=90.0,
        latest_odometry=odometry,
        latest_odometry_at=MODULE.time.monotonic(),
        grasp_adjust_active=False,
        active_docking_tolerances=(0.05, 0.08),
        docking_captured=True,
        docking_limits=(0.2, 0.12, 0.5),
        gait_minimums=(0.08, 0.06, 0.10),
        docking_stable_since=1.0,
        docking_stable_seconds=1.5,
        docking_stable_linear_speed=0.02,
        docking_stable_angular_speed=0.05,
        publish_command=lambda values: values,
        finish=lambda *values: finished.append(values),
    )
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert bool(finished) is succeeds
    if not succeeds:
        assert node.docking_captured is False


def test_goal_validation_accepts_finite_correlated_map_pose():
    assert MODULE.validate_navigation_goal(valid_goal(), 'map') is None
    message = valid_goal()
    message.mode = NavigationGoal.GRASP_ADJUST
    assert MODULE.validate_navigation_goal(message, 'map') is None


@pytest.mark.parametrize('invalid_mode', [0, 6])
def test_goal_validation_rejects_bad_id_frame_pose_and_quaternion(invalid_mode):
    message = valid_goal()
    message.mode = invalid_mode
    assert 'mode' in MODULE.validate_navigation_goal(message, 'map')
    message = valid_goal()
    message.request_id = 0
    assert 'nonzero' in MODULE.validate_navigation_goal(message, 'map')
    message = valid_goal()
    message.pose.header.frame_id = 'odom'
    assert 'frame' in MODULE.validate_navigation_goal(message, 'map')
    message = valid_goal()
    message.pose.pose.position.x = math.nan
    assert 'non-finite' in MODULE.validate_navigation_goal(message, 'map')
    message = valid_goal()
    message.pose.pose.orientation.w = 0.0
    assert 'quaternion' in MODULE.validate_navigation_goal(message, 'map')


def test_action_results_map_to_unity_terminal_states():
    assert MODULE.result_state(GoalStatus.STATUS_SUCCEEDED)[0] == NavigationStatus.SUCCEEDED
    assert MODULE.result_state(GoalStatus.STATUS_CANCELED)[0] == NavigationStatus.CANCELED
    assert MODULE.result_state(GoalStatus.STATUS_ABORTED)[0] == NavigationStatus.FAILED


def test_bridge_source_retries_startup_rejection_with_a_bound():
    source = SCRIPT.read_text(encoding='utf-8')
    assert 'self.pending_goal = original' in source
    assert 'self.next_send_at = self.execution_clock.now() + 0.5' in source
    assert '<= self.server_wait_timeout' in source


def test_target_staging_moves_back_along_final_heading():
    message = valid_goal()
    message.pose.pose.position.x = 2.0
    message.pose.pose.position.y = 3.0
    message.pose.pose.orientation.z = math.sin(math.pi / 4)
    message.pose.pose.orientation.w = math.cos(math.pi / 4)

    staged = MODULE.staging_pose(message.pose, 0.5)

    assert staged.pose.position.x == pytest.approx(2.0)
    assert staged.pose.position.y == pytest.approx(2.5)
    assert message.pose.pose.position.y == 3.0


def test_final_docking_uses_robot_frame_errors_and_tolerances():
    orientation = SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)
    current = SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0), orientation=orientation)
    goal = SimpleNamespace(position=SimpleNamespace(x=0.3, y=0.1), orientation=orientation)

    values, reached = MODULE.docking_command(current, goal, (0.5, 0.5, 0.8), (0.06, 0.1))
    assert values == pytest.approx((0.4, 0.3, 0.0))
    assert reached is False

    goal.position.x = 0.03
    goal.position.y = 0.02
    values, reached = MODULE.docking_command(current, goal, (0.5, 0.5, 0.8), (0.06, 0.1))
    assert values == (0.0, 0.0, 0.0)
    assert reached is True


def test_docking_stability_uses_measured_linear_and_angular_velocity():
    odometry = Odometry()
    odometry.twist.twist.linear.x = 0.01
    odometry.twist.twist.linear.y = -0.01
    odometry.twist.twist.angular.z = 0.04
    assert MODULE.odometry_is_stable(odometry, 0.02, 0.05)

    odometry.twist.twist.linear.x = 0.03
    assert not MODULE.odometry_is_stable(odometry, 0.02, 0.05)


def test_path_follower_advances_lookahead_with_precision_translation():
    orientation = SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)
    current = SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0), orientation=orientation)
    path = [
        SimpleNamespace(
            pose=SimpleNamespace(position=SimpleNamespace(x=x, y=0.05), orientation=orientation)
        )
        for x in (0.05, 0.20, 0.40, 0.60)
    ]

    values, index, reached = MODULE.path_follow_command(
        current, path, 0, 0.30, (0.5, 0.5, 0.8), 0.12
    )

    assert index == 2
    assert 0.4 < values[0] <= 0.5
    assert values[1] > 0.0
    assert values[2] > 0.0
    assert reached is False


def test_path_follower_blends_lateral_motion_and_rotation_at_corner():
    current = SimpleNamespace(
        position=SimpleNamespace(x=0.0, y=0.0),
        orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
    )
    target_orientation = SimpleNamespace(
        x=0.0, y=0.0, z=math.sin(math.pi / 4), w=math.cos(math.pi / 4)
    )
    path = [
        SimpleNamespace(
            pose=SimpleNamespace(
                position=SimpleNamespace(x=0.0, y=1.0), orientation=target_orientation
            )
        )
    ]

    values, _, reached = MODULE.path_follow_command(current, path, 0, 0.30, (0.5, 0.5, 0.8), 0.12)

    assert values[0] == 0.0
    assert 0.3 <= values[1] <= 0.5
    assert values[2] == pytest.approx(0.8)
    assert reached is False


def test_path_follower_rotates_in_place_when_target_is_behind():
    current = SimpleNamespace(
        position=SimpleNamespace(x=0.0, y=0.0),
        orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
    )
    orientation = SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)
    path = [
        SimpleNamespace(
            pose=SimpleNamespace(position=SimpleNamespace(x=-1.0, y=0.0), orientation=orientation)
        )
    ]

    values, _, reached = MODULE.path_follow_command(current, path, 0, 0.30, (0.5, 0.5, 0.8), 0.12)

    assert values == pytest.approx((0.0, 0.0, 0.8))
    assert reached is False


@pytest.mark.parametrize('mode', [NavigationGoal.TRANSIT, NavigationGoal.TARGET])
def test_path_turn_boost_applies_to_transit_without_speeding_loaded_return(monkeypatch, mode):
    node, commands, finished = bounded_entry_node(mode)
    node.require_physical_stop = False
    node.execution_clock = SimpleNamespace(now=lambda: 1.0)
    node.path_started_at, node.path_timeout = 0.0, 100.0
    node.latest_odometry_at = 100.0
    node.path_original = valid_goal()
    node.path_original.mode = mode
    node.path_original.pose.pose.position.x = -2.0
    node.path_poses = [copy.deepcopy(node.path_original.pose)]
    node.path_index = 0
    node.path_limits, node.gait_minimums = (0.4, 0.5, 0.6), (0.08, 0.06, 0.15)
    node.path_turn_max_angular = 1.0
    node.path_lookahead, node.path_waypoint_tolerance, node.path_heading_tolerance = (
        0.35,
        0.05,
        0.35,
    )
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    MODULE.ElderCareNavigationExecutor.update_path_following(node)
    assert commands[-1] == pytest.approx((0.0, 0.0, 1.0 if mode == NavigationGoal.TRANSIT else 0.6))
    assert not finished


@pytest.mark.parametrize('heading', [-math.pi / 2, -0.4, -0.2, 0.2, 0.4, math.pi / 2])
def test_faster_path_turn_preserves_sign_taper_and_walking_corner_speed(heading):
    current = valid_goal().pose.pose
    current.position.x = current.position.y = 0.0
    current.orientation.z, current.orientation.w = 0.0, 1.0
    waypoint = copy.deepcopy(valid_goal().pose)
    waypoint.pose.position.x = math.cos(heading)
    waypoint.pose.position.y = math.sin(heading)
    arguments = (current, [waypoint], 0, 0.35, (0.4, 0.5, 0.6), 0.05)
    baseline, _, _ = MODULE.path_follow_command(*arguments, heading_tolerance=0.35)
    faster, _, reached = MODULE.path_follow_command(
        *arguments, heading_tolerance=0.35, turn_max_angular=1.0
    )
    assert not reached
    if abs(heading) > 0.35:
        assert faster == pytest.approx(
            (0.0, 0.0, math.copysign(min(1.0, 1.5 * abs(heading)), heading))
        )
    else:
        assert faster == pytest.approx(baseline)
        assert faster[0] > 0 and abs(faster[2]) <= 0.6


@pytest.mark.parametrize(
    'mode,endpoint,distance,reverses',
    [
        (NavigationGoal.TRANSIT, -3.0, 1.5, True),
        (NavigationGoal.TRANSIT, 3.0, 1.5, False),
        (NavigationGoal.TARGET, -3.0, 1.5, False),
        (NavigationGoal.TRANSIT, -3.0, 0.0, False),
    ],
)
def test_only_enabled_transit_with_a_path_behind_starts_reverse(mode, endpoint, distance, reverses):
    goal = valid_goal()
    goal.mode = mode
    goal.pose.pose.position.x = endpoint
    odometry = Odometry()
    odometry.pose.pose.orientation.w = 1.0
    node = SimpleNamespace(
        accepted_goals={7: goal},
        cancel_requested=set(),
        current_request_id=7,
        execution_clock=SimpleNamespace(now=lambda: 1.0),
        path_initial_reverse_distance=distance,
        path_lookahead=0.35,
        latest_odometry=odometry,
        publish_status=Mock(),
        finish=Mock(),
    )
    future = SimpleNamespace(
        result=lambda: SimpleNamespace(
            status=GoalStatus.STATUS_SUCCEEDED,
            result=SimpleNamespace(path=SimpleNamespace(poses=[goal.pose])),
        )
    )
    MODULE.ElderCareNavigationExecutor.goal_result(node, 7, future)
    assert (node.path_reverse_start is not None) is reverses
    node.finish.assert_not_called()
    if reverses:
        command, _, reached = MODULE.path_follow_command(
            odometry.pose.pose,
            node.path_poses,
            0,
            0.35,
            (0.2, 0.12, 0.6),
            0.05,
            heading_tolerance=0.35,
            reverse=True,
        )
        assert command == pytest.approx((-0.2, 0.0, 0.0))
        assert not reached


def test_reverse_departure_hands_back_to_path_turn_without_a_standing_dwell(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    goal = valid_goal()
    goal.mode = NavigationGoal.TRANSIT
    goal.pose.pose.position.x = -3.0
    odometry = Odometry()
    odometry.pose.pose.orientation.w = 1.0
    commands = []
    node = SimpleNamespace(
        path_poses=[goal.pose],
        current_request_id=7,
        execution_clock=SimpleNamespace(now=lambda: 1.0),
        path_started_at=0.0,
        path_timeout=220.0,
        latest_odometry=odometry,
        latest_odometry_at=100.0,
        path_index=0,
        path_reverse_start=(0.0, 0.0),
        path_initial_reverse_distance=1.5,
        path_lookahead=0.35,
        path_limits=(0.4, 0.5, 0.6),
        path_waypoint_tolerance=0.05,
        gait_minimums=(0.08, 0.06, 0.15),
        path_heading_tolerance=0.35,
        path_original=goal,
        require_physical_stop=True,
        latest_control=stopped_physical_control(),
        latest_control_at=100.0,
        publish_command=commands.append,
        finish=Mock(),
    )
    node.latest_control['standing'] = False
    MODULE.ElderCareNavigationExecutor.update_path_following(node)
    assert commands[-1] == pytest.approx((-0.2, 0.0, 0.0))
    odometry.pose.pose.position.x = -1.5
    MODULE.ElderCareNavigationExecutor.update_path_following(node)
    assert node.path_reverse_start is None
    assert commands[-1] == pytest.approx((0.0, 0.0, 0.6))
    node.finish.assert_not_called()
    assert all(any(abs(v) > 0.0 for v in command) for command in commands)


@pytest.mark.parametrize(
    'physical,mode,distance,endpoint_offset,intermediate,corrects',
    [
        (True, NavigationGoal.TARGET, 0.30, 0.0, False, True),
        (True, NavigationGoal.TARGET, 0.41, 0.0, False, False),
        (False, NavigationGoal.TARGET, 0.30, 0.0, False, False),
        (True, NavigationGoal.TRANSIT, 0.30, 0.0, False, True),
        (False, NavigationGoal.TRANSIT, 0.30, 0.0, False, False),
        (True, NavigationGoal.TRANSIT, 0.41, 0.0, False, False),
        (True, NavigationGoal.TRANSIT, 0.30, 0.06, False, False),
        (True, NavigationGoal.TRANSIT, 0.30, 0.0, True, False),
        (True, NavigationGoal.TARGET, 0.30, 0.06, False, False),
        (True, NavigationGoal.TARGET, 0.30, 0.0, True, False),
    ],
)
def test_physical_last_segment_preserves_mode_heading_without_early_success(
    monkeypatch, physical, mode, distance, endpoint_offset, intermediate, corrects
):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    goal = valid_goal()
    goal.mode = mode
    goal.pose.pose.position.x = distance
    odometry = Odometry()
    odometry.pose.pose.orientation.z = math.sin(0.4 / 2)
    odometry.pose.pose.orientation.w = math.cos(0.4 / 2)
    endpoint = valid_goal().pose
    endpoint.pose.position.x = distance + endpoint_offset
    path = [endpoint]
    if intermediate:
        waypoint = valid_goal().pose
        waypoint.pose.position.y = 0.5
        path = [waypoint, endpoint]
    original_command = (0.2, 0.06, 0.1)
    observed_arguments = []

    def observe_path_command(*arguments, **_kwargs):
        observed_arguments.append(arguments)
        return original_command, 0, False

    monkeypatch.setattr(MODULE, 'path_follow_command', observe_path_command)
    commands, finished = [], []
    node = SimpleNamespace(
        path_poses=path,
        current_request_id=7,
        execution_clock=SimpleNamespace(now=lambda: 1.0),
        path_started_at=0.0,
        path_timeout=220.0,
        latest_odometry=odometry,
        latest_odometry_at=100.0,
        require_physical_stop=physical,
        latest_control=stopped_physical_control(),
        latest_control_at=100.0,
        path_index=0,
        path_lookahead=0.4,
        path_limits=(0.6, 0.3, 0.8),
        docking_limits=(0.25, 0.12, 0.5),
        path_waypoint_tolerance=0.05,
        gait_minimums=(0.08, 0.06, 0.1),
        path_heading_tolerance=0.8,
        path_original=goal,
        docking_tolerances=(0.08, 0.10),
        docking_goal=None,
        publish_command=commands.append,
        finish=lambda *arguments: finished.append(arguments),
    )
    MODULE.ElderCareNavigationExecutor.update_path_following(node)
    assert observed_arguments[0][-1] is (physical and mode == NavigationGoal.TARGET)
    control_goal = copy.deepcopy(goal.pose.pose)
    if mode == NavigationGoal.TRANSIT:
        control_goal.orientation = copy.deepcopy(odometry.pose.pose.orientation)
    expected_limits = (
        tuple(
            min(limit, maximum) for limit, maximum in zip(node.docking_limits, (0.12, 0.08, 0.25))
        )
        if mode == NavigationGoal.TRANSIT
        else node.docking_limits
    )
    expected = MODULE.docking_command(
        odometry.pose.pose,
        control_goal,
        expected_limits,
        node.docking_tolerances,
        node.gait_minimums,
    )[0]
    assert commands == [expected if corrects else original_command]
    assert not finished and node.docking_goal is None and node.path_poses == path
    if corrects and mode == NavigationGoal.TARGET:
        assert commands[0] == (0.0, 0.0, -0.5)
    if corrects and mode == NavigationGoal.TRANSIT:
        assert commands[0][2] == 0.0 and any(abs(value) > 0.0 for value in commands[0][:2])
    assert goal.pose.pose.orientation.w == 1.0


@pytest.mark.parametrize('heading', [0.0, math.pi / 2, -math.pi / 2, math.pi])
@pytest.mark.parametrize(
    'offset', [(0.12, 0.02), (-0.12, 0.02), (0.02, -0.12), (0.30, 0.02), (0.02, -0.30)]
)
def test_transit_final_segment_does_not_chase_position_bearing(monkeypatch, heading, offset):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    goal = valid_goal()
    goal.mode = NavigationGoal.TRANSIT
    goal.pose.pose.position.x, goal.pose.pose.position.y = offset
    odometry = Odometry()
    odometry.pose.pose.orientation.z = math.sin(heading / 2)
    odometry.pose.pose.orientation.w = math.cos(heading / 2)
    commands, finished = [], []
    node = SimpleNamespace(
        path_poses=[goal.pose],
        current_request_id=7,
        execution_clock=SimpleNamespace(now=lambda: 1.0),
        path_started_at=0.0,
        path_timeout=220.0,
        latest_odometry=odometry,
        latest_odometry_at=100.0,
        require_physical_stop=True,
        latest_control=stopped_physical_control(),
        latest_control_at=100.0,
        path_index=0,
        path_lookahead=0.4,
        path_limits=(0.2, 0.12, 0.5),
        docking_limits=(0.2, 0.12, 0.5),
        path_waypoint_tolerance=0.05,
        gait_minimums=(0.08, 0.06, 0.1),
        path_heading_tolerance=0.8,
        path_original=goal,
        docking_tolerances=(0.08, 0.10),
        docking_goal=None,
        publish_command=commands.append,
        finish=lambda *arguments: finished.append(arguments),
    )
    MODULE.ElderCareNavigationExecutor.update_path_following(node)
    control_goal = copy.deepcopy(goal.pose.pose)
    control_goal.orientation = copy.deepcopy(odometry.pose.pose.orientation)
    expected, reached = MODULE.docking_command(
        odometry.pose.pose,
        control_goal,
        (0.12, 0.08, 0.25),
        node.docking_tolerances,
        node.gait_minimums,
    )
    assert commands == [expected] and not reached and commands[0][2] == 0.0
    assert abs(commands[0][0]) <= 0.12 and abs(commands[0][1]) <= 0.08
    assert not finished and node.docking_goal is None and node.path_poses == [goal.pose]


def test_close_final_waypoint_behind_robot_does_not_stall_on_goal_heading():
    current = valid_goal().pose.pose
    current.position.x = 0.20
    final = valid_goal().pose
    command, index, reached = MODULE.path_follow_command(
        current, [final], 0, 0.4, (0.2, 0.12, 0.5), 0.05, (0.08, 0.06, 0.1), 0.5
    )
    assert index == 0 and not reached
    assert command[:2] == (0.0, 0.0)
    assert abs(command[2]) == 0.5


@pytest.mark.parametrize(
    'lateral_error,expected_lateral', [(0.01, False), (0.04, False), (0.06, True), (-0.06, True)]
)
def test_stable_path_tracking_suppresses_small_cross_track_gait_steps(
    lateral_error, expected_lateral
):
    current = valid_goal().pose.pose
    waypoint = valid_goal().pose
    waypoint.pose.position.x = 1.0
    waypoint.pose.position.y = lateral_error
    commands, index, reached = MODULE.path_follow_command(
        current, [waypoint], 0, 0.4, (0.2, 0.12, 0.5), 0.05, (0.08, 0.06, 0.1), 0.8, True
    )
    assert index == 0 and not reached and commands[0] > 0.0
    assert (abs(commands[1]) > 0.0) is expected_lateral
    if expected_lateral:
        assert commands[1] * lateral_error > 0.0


@pytest.mark.parametrize(
    'heading_error,expected_angular', [(0.04, False), (-0.04, False), (0.10, True), (-0.10, True)]
)
def test_stable_path_tracking_suppresses_small_heading_gait_steps(heading_error, expected_angular):
    current = valid_goal().pose.pose
    current.orientation.z = math.sin(-heading_error / 2.0)
    current.orientation.w = math.cos(-heading_error / 2.0)
    waypoint = valid_goal().pose
    waypoint.pose.position.x = 1.0
    commands, _, reached = MODULE.path_follow_command(
        current, [waypoint], 0, 0.4, (0.2, 0.12, 0.5), 0.05, (0.08, 0.06, 0.1), 0.8, True
    )
    assert not reached and commands[0] > 0.0
    assert (abs(commands[2]) > 0.0) is expected_angular
    if expected_angular:
        assert commands[2] * heading_error > 0.0


def test_default_path_tracking_keeps_existing_small_error_corrections():
    current = valid_goal().pose.pose
    waypoint = valid_goal().pose
    waypoint.pose.position.x, waypoint.pose.position.y = 1.0, 0.04
    commands, _, reached = MODULE.path_follow_command(
        current, [waypoint], 0, 0.4, (0.2, 0.12, 0.5), 0.05, (0.08, 0.06, 0.1), 0.8
    )
    assert not reached and commands[1] > 0.0 and commands[2] > 0.0


def test_position_path_does_not_turn_to_final_pose_before_reaching_waypoint():
    current = valid_goal().pose.pose
    final = valid_goal().pose
    final.pose.position.x = 0.20
    final.pose.orientation.z, final.pose.orientation.w = 1.0, 0.0
    command, _, reached = MODULE.path_follow_command(
        current, [final], 0, 0.4, (0.2, 0.12, 0.5), 0.05, (0.08, 0.06, 0.1), 0.5
    )
    assert not reached
    assert command[0] > 0.0
    assert command[1:] == (0.0, 0.0)
    current.position.x = 0.18
    command, _, reached = MODULE.path_follow_command(
        current, [final], 0, 0.4, (0.2, 0.12, 0.5), 0.05, (0.08, 0.06, 0.1), 0.5
    )
    assert reached and command == (0.0, 0.0, 0.0)


def test_path_follower_accepts_heading_inside_gait_window():
    current = SimpleNamespace(
        position=SimpleNamespace(x=0.0, y=0.0),
        orientation=SimpleNamespace(
            x=0.0, y=0.0, z=math.sin((math.pi - 0.4) / 2.0), w=math.cos((math.pi - 0.4) / 2.0)
        ),
    )
    target_orientation = SimpleNamespace(x=0.0, y=0.0, z=1.0, w=0.0)
    path = [
        SimpleNamespace(
            pose=SimpleNamespace(
                position=SimpleNamespace(x=-1.0, y=0.0), orientation=target_orientation
            )
        )
    ]

    values, _, reached = MODULE.path_follow_command(
        current, path, 0, 0.30, (0.5, 0.5, 0.8), 0.12, heading_tolerance=0.5
    )

    assert values[0] > 0.0
    assert values[2] > 0.0
    assert reached is False


@pytest.mark.parametrize(
    'mode, distance, intermediate, handoff',
    [
        (NavigationGoal.TARGET, 0.15, False, True),
        (NavigationGoal.TARGET, 0.21, False, False),
        (NavigationGoal.TRANSIT, 0.15, False, False),
        (NavigationGoal.TARGET, 0.15, True, False),
    ],
)
def test_target_path_handoff_brakes_before_final_docking(
    monkeypatch, mode, distance, intermediate, handoff
):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    goal = valid_goal()
    goal.mode = mode
    goal.pose.pose.position.x = distance
    goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = 1.0, 0.0
    odometry = Odometry()
    odometry.pose.pose.orientation.w = 1.0
    if intermediate:
        waypoint = valid_goal().pose
        waypoint.pose.position.y = 0.5
        path = [waypoint, goal.pose]
        monkeypatch.setattr(
            MODULE,
            'path_follow_command',
            lambda *arguments, **_kwargs: ((0.08, 0.06, 0.1), 0, False),
        )
    else:
        path = [goal.pose]
    commands, statuses, finished = [], [], []
    executor = SimpleNamespace(
        path_poses=path,
        current_request_id=7,
        execution_clock=SimpleNamespace(now=lambda: 1.0),
        path_started_at=0.0,
        path_timeout=220.0,
        latest_odometry=odometry,
        latest_odometry_at=100.0,
        path_index=0,
        path_lookahead=0.4,
        path_limits=(0.2, 0.096, 0.4),
        path_waypoint_tolerance=0.05,
        gait_minimums=(0.08, 0.06, 0.1),
        path_heading_tolerance=0.5,
        path_original=goal,
        docking_tolerances=(0.08, 0.10),
        docking_goal=None,
        publish_command=commands.append,
        publish_status=lambda *values: statuses.append(values),
        finish=lambda *values: finished.append(values),
    )
    MODULE.ElderCareNavigationExecutor.update_path_following(executor)
    assert not finished
    if handoff:
        assert commands and all(values == (0.0, 0.0, 0.0) for values in commands)
        assert executor.path_poses == []
        assert executor.docking_goal is goal.pose
        assert executor.active_docking_tolerances == (0.08, 0.10)
        assert executor.retreat_braking is True
        assert executor.retreat_transition_stable_since is None
        assert executor.docking_captured is False
        assert statuses[0][1] == NavigationStatus.ACTIVE
    else:
        assert executor.path_poses == path
        assert executor.docking_goal is None
        assert any(abs(value) > 0.0 for value in commands[0])


@pytest.mark.parametrize('mode', [NavigationGoal.TRANSIT, NavigationGoal.TARGET])
@pytest.mark.parametrize('pose_stop', [False, True])
@pytest.mark.parametrize(
    'distance,intermediate,capture_distance,captures',
    [
        (0.09, False, 0.10, True),
        (0.11, False, 0.10, False),
        (0.09, True, 0.10, False),
        (0.02, False, 0.10, True),
        (0.25, False, 0.30, True),
        (0.25, True, 0.30, False),
        (0.31, False, 0.30, False),
    ],
)
def test_final_path_preserves_original_tolerance_and_physical_stop(
    monkeypatch, mode, pose_stop, distance, intermediate, capture_distance, captures
):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    goal = valid_goal()
    goal.mode = mode
    goal.pose.pose.position.x = distance
    goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = 1.0, 0.0
    odometry = Odometry()
    odometry.pose.pose.orientation.w = 1.0
    path = [goal.pose]
    if intermediate:
        path.insert(0, valid_goal().pose)
        monkeypatch.setattr(
            MODULE,
            'path_follow_command',
            lambda *arguments, **_kwargs: ((0.08, 0.06, 0.1), 0, False),
        )
    commands, finished = [], []
    node = SimpleNamespace(
        path_poses=path,
        current_request_id=7,
        execution_clock=SimpleNamespace(now=lambda: 119.0),
        path_started_at=0.0,
        path_timeout=120.0,
        latest_odometry=odometry,
        latest_odometry_at=100.0,
        require_physical_stop=True,
        transit_use_pose_stop=pose_stop,
        transit_tolerances=(0.20, 0.20),
        latest_control=stopped_physical_control(),
        latest_control_at=100.0,
        path_index=0,
        path_lookahead=0.4,
        path_limits=(0.2, 0.096, 0.4),
        docking_limits=(0.25, 0.12, 0.5),
        path_waypoint_tolerance=0.05,
        path_docking_distance=capture_distance,
        gait_minimums=(0.08, 0.06, 0.1),
        path_heading_tolerance=0.8,
        path_original=goal,
        docking_tolerances=(0.08, 0.10),
        direct_tolerances=(0.05, 0.08),
        docking_timeout=90.0,
        docking_goal=None,
        docking_calibration_key='old',
        docking_capture_bias=(0.03, 0.02, 0.0),
        docking_bias_motion=(0.1, 0.06, 0.0),
        publish_command=commands.append,
        publish_status=lambda *values: None,
        finish=lambda *values: finished.append(values),
    )
    MODULE.ElderCareNavigationExecutor.update_path_following(node)
    assert not finished
    if captures:
        assert all(command == (0.0, 0.0, 0.0) for command in commands)
        if mode == NavigationGoal.TARGET:
            assert node.path_poses == [] and node.docking_goal is goal.pose
            assert node.active_docking_tolerances == (0.08, 0.10)
            assert node.docking_capture_bias == (0.03, 0.02, 0.0)
            assert node.docking_started_at == 119.0
            assert not node.docking_captured and node.docking_stable_since == 0.0
            return
        assert node.path_poses == [] and node.docking_goal is not goal.pose
        assert node.docking_goal.pose.position == goal.pose.pose.position
        expected_orientation = (
            goal.pose.pose.orientation if pose_stop else odometry.pose.pose.orientation
        )
        assert node.docking_goal.pose.orientation == expected_orientation
        assert goal.pose.pose.orientation.z == 1.0
        assert node.active_docking_tolerances == ((0.20, 0.20) if pose_stop else (0.05, 0.08))
        assert (
            node.docking_started_at + node.docking_timeout
            == node.path_started_at + node.path_timeout
        )
        assert node.docking_calibration_key is None
        assert node.docking_capture_bias == node.docking_bias_motion == (0.0, 0.0, 0.0)
        assert not node.docking_captured and node.docking_stable_since == 0.0
    else:
        assert node.path_poses == path and node.docking_goal is None


@pytest.mark.parametrize(
    'mode, captures', [(NavigationGoal.TARGET, True), (NavigationGoal.DIRECT, True)]
)
def test_return_mean_capture_keeps_original_final_pose_and_stop_checks(mode, captures):
    odometry = Odometry()
    odometry.pose.pose.orientation.w = 1.0
    odometry.pose.pose.position.x = 0.03
    odometry.twist.twist.linear.x = 0.04
    goal = valid_goal().pose
    commands, finished = [], []
    samples = [(index / 10.0, odometry.pose.pose) for index in range(11)]
    clock = SimpleNamespace(value=1.0)
    executor = SimpleNamespace(
        docking_goal=goal,
        current_request_id=7,
        execution_clock=SimpleNamespace(now=lambda: clock.value),
        docking_started_at=0.0,
        docking_timeout=90.0,
        latest_odometry=odometry,
        latest_odometry_at=MODULE.time.monotonic(),
        grasp_adjust_active=False,
        active_docking_tolerances=(0.08, 0.10),
        active_docking_mode=mode,
        docking_captured=False,
        docking_pose_samples=samples,
        docking_limits=(0.25, 0.12, 0.5),
        gait_minimums=(0.08, 0.06, 0.1),
        docking_stable_linear_speed=0.02,
        docking_stable_angular_speed=0.05,
        docking_stable_seconds=1.5,
        docking_stable_since=0.0,
        command_mode='move',
        publish_command=commands.append,
        finish=lambda *values: finished.append(values),
    )
    MODULE.ElderCareNavigationExecutor.update_docking(executor)
    assert executor.docking_captured is captures
    assert not finished
    if captures:
        assert commands[-1] == (0.0, 0.0, 0.0)
        odometry.twist.twist.linear.x = 0.0
        clock.value = 2.0
        MODULE.ElderCareNavigationExecutor.update_docking(executor)
        assert not finished
        odometry.pose.pose.position.x = 0.081
        clock.value = 3.6
        MODULE.ElderCareNavigationExecutor.update_docking(executor)
        assert not finished
        assert executor.docking_captured is False


@pytest.mark.parametrize(
    'docking, values',
    [(True, (0.08, 0.0, 0.0)), (True, (0.0, 0.0, 0.0)), (False, (0.08, 0.0, 0.0))],
)
def test_ordinary_docking_retains_normal_route_without_touching_arm_control(docking, values):
    normal, precision = [], []
    executor = SimpleNamespace(
        execution_clock=SimpleNamespace(paused=False, now=lambda: 1.0),
        command_mode='move',
        last_motion_command=(0.08, 0.0, 0.0),
        grasp_adjust_active=False,
        docking_goal=valid_goal().pose if docking else None,
        command_mode_for=MODULE.ElderCareNavigationExecutor.command_mode_for,
        command_publisher=SimpleNamespace(publish=normal.append),
        precision_command_publisher=SimpleNamespace(publish=precision.append),
    )
    MODULE.ElderCareNavigationExecutor.publish_command(executor, values)
    assert len(normal) == 1
    assert (normal[0].linear.x, normal[0].linear.y, normal[0].angular.z) == values
    assert precision == []


@pytest.mark.parametrize(
    'docking,enabled,precise',
    [
        (True, True, True),
        (True, False, False),
        (False, True, False),
    ],
)
def test_target_final_docking_move_and_stop_use_the_same_selected_channel(
    docking, enabled, precise
):
    normal, precision = [], []
    executor = SimpleNamespace(
        execution_clock=SimpleNamespace(paused=False, now=lambda: 1.0),
        command_mode='move',
        active_docking_mode=NavigationGoal.TARGET,
        target_precision_control=enabled,
        docking_goal=valid_goal().pose if docking else None,
        last_motion_command=(0.08, 0.0, 0.0),
        grasp_adjust_active=False,
        command_mode_for=MODULE.ElderCareNavigationExecutor.command_mode_for,
        command_publisher=SimpleNamespace(publish=normal.append),
        precision_command_publisher=SimpleNamespace(publish=precision.append),
    )
    MODULE.ElderCareNavigationExecutor.publish_command(executor, (0.08, 0.0, 0.0))
    MODULE.ElderCareNavigationExecutor.publish_command(executor, (0.0, 0.0, 0.0))
    assert [message.linear.x for message in normal] == ([0.0, 0.0] if precise else [0.08, 0.0])
    assert [message.linear.x for message in precision] == ([0.08, 0.0] if precise else [])


def test_target_final_docking_sends_precision_stop_before_releasing_its_goal():
    executor = SimpleNamespace(
        current_request_id=7,
        finalized=set(),
        cancel_requested=set(),
        active_reported=set(),
        active_docking_mode=NavigationGoal.TARGET,
        target_precision_control=True,
        docking_goal=valid_goal().pose,
        grasp_adjust_active=False,
        publish_command=Mock(),
        publish_status=Mock(),
    )
    MODULE.ElderCareNavigationExecutor.finish(executor, 7, NavigationStatus.SUCCEEDED, 'stopped')
    executor.publish_command.assert_called_once_with((0.0, 0.0, 0.0))
    assert executor.docking_goal is None


def test_retreat_corrects_yaw_before_original_broad_yaw_gate():
    current = valid_goal().pose.pose
    target = valid_goal().pose.pose
    current.orientation.z, current.orientation.w = math.sin(-0.15 / 2.0), math.cos(-0.15 / 2.0)
    values, reached = MODULE.retreat_docking_command(
        current, target, (0.25, 0.12, 0.5), (0.10, 0.25), (0.08, 0.06, 0.10)
    )
    assert not reached
    assert values[:2] == (0.0, 0.0)
    assert 0.0 < values[2] <= 0.20
    _, accepted_pose = MODULE.docking_command(
        current, target, (0.25, 0.12, 0.5), (0.10, 0.25), (0.08, 0.06, 0.10)
    )
    assert accepted_pose


@pytest.mark.parametrize('stationary', [False, True])
def test_braking_bias_survives_moving_outer_band_but_does_not_drive_valid_stationary_pose(
    stationary,
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    node.active_docking_mode = NavigationGoal.TARGET
    node.docking_capture_bias = (0.04, 0.0, 0.0)
    node.docking_bias_motion = (-0.08, 0.0, 0.0)
    node.command_mode = 'stop' if stationary else 'move'
    node.latest_odometry.twist.twist.linear.x = 0.0 if stationary else -0.04
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert node.docking_captured is stationary
    assert not finished
    if stationary:
        assert commands[-1] == (0.0, 0.0, 0.0)
    else:
        assert commands[-1][0] < 0.0


@pytest.mark.parametrize(
    'values',
    [
        (0.2, 0.0, 0.0),
        (0.0, 0.12, 0.0),
        (0.0, 0.0, 0.5),
        (0.2, 0.08, 0.3),
    ],
)
def test_all_nonzero_gait_commands_share_continuous_move_mode(values):
    assert MODULE.ElderCareNavigationExecutor.command_mode_for(values) == 'move'


def test_zero_gait_command_uses_stop_mode():
    assert MODULE.ElderCareNavigationExecutor.command_mode_for((0.0, 0.0, 0.0)) == 'stop'


def test_docking_waits_through_stopping_sway_but_corrects_large_drift():
    import time

    now, commands, finished = [1.0], [], []
    odom = Odometry()
    odom.pose.pose.orientation.w = 1.0
    goal = valid_goal().pose
    goal.pose.position.x = 0.03
    node = SimpleNamespace(
        docking_goal=goal,
        current_request_id=1,
        execution_clock=SimpleNamespace(now=lambda: now[0]),
        docking_started_at=0.0,
        docking_timeout=90.0,
        get_clock=clock_from_odometry(odom),
        latest_odometry=odom,
        latest_odometry_at=time.monotonic(),
        active_docking_tolerances=(0.035, 0.05),
        docking_captured=False,
        docking_limits=(0.2, 0.12, 0.5),
        gait_minimums=(0.08, 0.06, 0.1),
        docking_stable_linear_speed=0.02,
        docking_stable_angular_speed=0.04,
        docking_stable_since=0.0,
        docking_stable_seconds=1.5,
        publish_command=commands.append,
        finish=lambda *args: finished.append(args),
    )

    def update():
        return MODULE.ElderCareNavigationExecutor.update_docking(node)

    odom.twist.twist.linear.x = 0.08
    update()
    assert commands[-1] == (0.0, 0.0, 0.0) and node.docking_captured
    goal.pose.position.x = 0.075  # Even beyond exit tolerance, finish braking first.
    update()
    assert commands[-1] == (0.0, 0.0, 0.0) and not finished
    goal.pose.position.x = 0.05
    odom.twist.twist.linear.x = 0.0
    update()
    now[0] = 3.0
    update()
    assert not finished and not node.docking_captured
    goal.pose.position.x = 0.03
    now[0] = 3.1
    update()
    now[0] = 5.0
    update()
    assert finished[-1][1] == NavigationStatus.SUCCEEDED
    goal.pose.position.x = 0.10  # Hysteresis must not accept an arbitrary miss.
    update()
    assert commands[-1] == (0.0, 0.0, 0.0) and not node.docking_captured
    update()
    assert commands[-1][0] > 0


def test_grasp_adjustment_requires_a_measured_step_and_stable_stop():
    now, commands, finished = [1.0], [], []
    odom = Odometry()
    odom.pose.pose.orientation.w = 1.0
    goal = valid_goal().pose
    goal.pose.position.y = 0.023
    node = SimpleNamespace(
        get_clock=clock_from_odometry(odom),
        latest_odometry=odom,
        docking_goal=goal,
        grasp_adjust_start_pose=None,
        grasp_adjust_commanded_at=0.0,
        grasp_adjust_braking=False,
        grasp_adjust_pulses=0,
        grasp_adjust_max_motion=0.08,
        grasp_adjust_stop_motion=0.012,
        grasp_adjust_min_motion=0.007,
        grasp_adjust_pulse_seconds=0.5,
        docking_limits=(0.2, 0.12, 0.5),
        direct_tolerances=(0.035, 0.05),
        gait_minimums=(0.08, 0.06, 0.1),
        docking_stable_linear_speed=0.02,
        docking_stable_angular_speed=0.05,
        docking_stable_since=0.0,
        docking_stable_seconds=1.5,
        current_request_id=7,
        publish_command=lambda values: commands.append(values) or values,
        finish=lambda *args: finished.append(args),
    )

    def update():
        odom.header.stamp.sec = int(now[0])
        odom.header.stamp.nanosec = int((now[0] % 1) * 1e9)
        MODULE.ElderCareNavigationExecutor.update_grasp_adjustment(node, now[0])

    update()
    assert commands[-1][1] > 0 and not finished
    odom.pose.pose.position.y = 0.009
    now[0] = 1.2
    update()
    assert commands[-1][1] > 0 and not finished
    odom.pose.pose.position.y = 0.015
    now[0] = 1.3
    update()
    assert commands[-1] == (0.0, 0.0, 0.0) and not finished
    # Body sway below the stop distance must not restart the gait pulse.
    odom.pose.pose.position.y = 0.009
    now[0] = 1.4
    update()
    assert commands[-1] == (0.0, 0.0, 0.0) and node.grasp_adjust_braking
    now[0] = 3.2
    update()
    assert finished[-1][1] == NavigationStatus.SUCCEEDED


def test_precision_feedback_reacts_before_the_next_planning_tick():
    calls = []
    node = SimpleNamespace(
        grasp_adjust_active=True,
        execution_clock=SimpleNamespace(paused=False),
        update_docking=lambda: calls.append('update'),
    )
    odom = Odometry()
    MODULE.ElderCareNavigationExecutor.receive_odometry(node, odom)
    assert node.latest_odometry is odom and calls == ['update']
    node.execution_clock.paused = True
    MODULE.ElderCareNavigationExecutor.receive_odometry(node, odom)
    node.execution_clock.paused = False
    node.grasp_adjust_active = False
    MODULE.ElderCareNavigationExecutor.receive_odometry(node, odom)
    assert calls == ['update']


def test_grasp_adjustment_fails_when_command_did_not_move_base():
    now, finished = [1.0], []
    odom = Odometry()
    odom.pose.pose.orientation.w = 1.0
    goal = valid_goal().pose
    goal.pose.position.y = 0.023
    node = SimpleNamespace(
        get_clock=clock_from_odometry(odom),
        latest_odometry=odom,
        docking_goal=goal,
        grasp_adjust_start_pose=None,
        grasp_adjust_commanded_at=0.0,
        grasp_adjust_braking=False,
        grasp_adjust_pulses=0,
        grasp_adjust_max_motion=0.08,
        grasp_adjust_stop_motion=0.012,
        grasp_adjust_min_motion=0.007,
        grasp_adjust_pulse_seconds=0.5,
        docking_limits=(0.2, 0.12, 0.5),
        direct_tolerances=(0.035, 0.05),
        gait_minimums=(0.08, 0.06, 0.1),
        docking_stable_linear_speed=0.02,
        docking_stable_angular_speed=0.05,
        docking_stable_since=0.0,
        docking_stable_seconds=1.5,
        current_request_id=7,
        publish_command=lambda values: values,
        finish=lambda *args: finished.append(args),
    )

    def update():
        odom.header.stamp.sec = int(now[0])
        odom.header.stamp.nanosec = int((now[0] % 1) * 1e9)
        MODULE.ElderCareNavigationExecutor.update_grasp_adjustment(node, now[0])

    update()
    now[0] = 1.6
    update()
    assert not finished
    now[0] = 3.2
    update()
    assert finished[-1][1] == NavigationStatus.FAILED
    assert 'no measurable' in finished[-1][2]


def test_retreat_finishes_with_safe_clearance_without_weakening_visual_alignment():
    for mode in (NavigationGoal.RETREAT, NavigationGoal.DIRECT):
        goal = valid_goal()
        goal.mode = mode
        goal.pose.pose.position.x = 0.05
        node = SimpleNamespace(
            goal_frame='map',
            supersede_current=lambda _: None,
            execution_clock=SimpleNamespace(now=lambda: 1.0),
            direct_tolerances=(0.035, 0.05),
            publish_status=lambda *_: None,
        )
        MODULE.ElderCareNavigationExecutor.receive_goal(node, goal)
        if mode == NavigationGoal.RETREAT:
            assert node.active_docking_tolerances == (0.10, 0.25)
        current = Odometry().pose.pose
        current.orientation.w = 1.0
        command, reached = MODULE.docking_command(
            current,
            goal.pose.pose,
            (0.2, 0.12, 0.5),
            node.active_docking_tolerances,
            (0.08, 0.06, 0.1),
        )
        assert reached == (mode == NavigationGoal.RETREAT)
        assert (command == (0.0, 0.0, 0.0)) == reached


@pytest.mark.parametrize(
    'x,y,expected',
    [(0.025, 0.0, True), (-0.025, 0.0, False), (0.0, 0.025, False), (0.055, 0.0, False)],
)
def test_precision_terminal_rejects_reverse_cross_sway_and_overshoot(x, y, expected):
    odom = Odometry()
    odom.pose.pose.orientation.w = 1.0
    initial = Odometry().pose.pose
    initial.orientation.w = 1.0
    goal = valid_goal().pose
    goal.pose.position.x = 0.025
    odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
    odom.header.stamp.sec = 4
    finished = []
    node = SimpleNamespace(
        get_clock=clock_from_odometry(odom),
        latest_odometry=odom,
        docking_goal=goal,
        grasp_adjust_start_pose=initial,
        grasp_adjust_commanded_at=1.0,
        grasp_adjust_commanded_stamp=1.0,
        grasp_adjust_braking=True,
        grasp_adjust_pulses=1,
        grasp_adjust_max_motion=0.08,
        grasp_adjust_stop_motion=0.012,
        grasp_adjust_min_motion=0.007,
        grasp_adjust_pulse_seconds=1.5,
        docking_limits=(0.2, 0.12, 0.5),
        direct_tolerances=(0.035, 0.05),
        gait_minimums=(0.08, 0.06, 0.1),
        docking_stable_linear_speed=0.02,
        docking_stable_angular_speed=0.05,
        docking_stable_since=1.0,
        docking_stable_seconds=1.5,
        current_request_id=7,
        publish_command=lambda v: v,
        finish=lambda *a: finished.append(a),
    )
    MODULE.ElderCareNavigationExecutor.update_grasp_adjustment(node, 4.0)
    assert (finished[-1][1] == NavigationStatus.SUCCEEDED) == expected


def test_precision_progress_separates_rotation_from_translation():
    start = Odometry().pose.pose
    start.orientation.w = 1.0
    goal = Odometry().pose.pose
    goal.orientation.z, goal.orientation.w = math.sin(0.1), math.cos(0.1)
    current = Odometry().pose.pose
    current.orientation.z, current.orientation.w = math.sin(0.06), math.cos(0.06)
    progress = MODULE.precision_progress(start, current, goal)
    assert progress['progress_m'] == 0.0
    assert progress['yaw_improvement_rad'] == pytest.approx(0.12)


def test_precision_pulse_uses_simulation_time_and_keeps_one_axis():
    odom = Odometry()
    odom.pose.pose.orientation.w = 1.0
    initial = Odometry().pose.pose
    initial.orientation.w = 1.0
    goal = valid_goal().pose
    goal.pose.position.x = 0.025
    odom.pose.pose.position.y = 0.004  # Sway must not request a lateral step.
    odom.header.stamp.sec = 1
    odom.header.stamp.nanosec = 200000000
    sent, finished = [], []
    node = SimpleNamespace(
        get_clock=clock_from_odometry(odom),
        latest_odometry=odom,
        docking_goal=goal,
        grasp_adjust_start_pose=initial,
        grasp_adjust_commanded_at=1.0,
        grasp_adjust_commanded_stamp=1.0,
        grasp_adjust_braking=False,
        grasp_adjust_pulses=0,
        grasp_adjust_max_motion=0.08,
        grasp_adjust_stop_motion=0.012,
        grasp_adjust_min_motion=0.007,
        grasp_adjust_pulse_seconds=1.5,
        docking_limits=(0.2, 0.12, 0.5),
        direct_tolerances=(0.035, 0.05),
        gait_minimums=(0.08, 0.06, 0.1),
        docking_stable_linear_speed=0.02,
        docking_stable_angular_speed=0.05,
        docking_stable_since=0.0,
        docking_stable_seconds=1.5,
        current_request_id=7,
        publish_command=lambda v: sent.append(v) or v,
        finish=lambda *a: finished.append(a),
    )
    MODULE.ElderCareNavigationExecutor.update_grasp_adjustment(node, 10.0)
    assert sent[-1] == (0.08, 0.0, 0.0) and not node.grasp_adjust_braking
    odom.header.stamp.sec = 3
    MODULE.ElderCareNavigationExecutor.update_grasp_adjustment(node, 10.1)
    assert sent[-1] == (0.0, 0.0, 0.0) and node.grasp_adjust_braking
    odom.header.stamp.sec = 0  # Reset during an active pulse is a failure.
    MODULE.ElderCareNavigationExecutor.update_grasp_adjustment(node, 10.2)
    assert finished[-1][1] == NavigationStatus.FAILED
    assert 'backwards' in finished[-1][2]


@pytest.mark.parametrize('heading_error', [0.08, -0.08])
def test_precision_adjustment_corrects_heading_before_small_translation(heading_error):
    odom = Odometry()
    odom.pose.pose.orientation.w = 1.0
    odom.header.stamp.sec = 1
    goal = valid_goal().pose
    goal.pose.position.x = 0.04
    goal.pose.orientation.z, goal.pose.orientation.w = (
        math.sin(heading_error / 2),
        math.cos(heading_error / 2),
    )
    sent = []
    node = SimpleNamespace(
        get_clock=clock_from_odometry(odom),
        latest_odometry=odom,
        docking_goal=goal,
        grasp_adjust_start_pose=None,
        grasp_adjust_commanded_at=0.0,
        grasp_adjust_braking=False,
        grasp_adjust_pulses=0,
        grasp_adjust_max_motion=0.08,
        grasp_adjust_stop_motion=0.012,
        grasp_adjust_min_motion=0.007,
        grasp_adjust_pulse_seconds=1.5,
        docking_limits=(0.2, 0.12, 0.5),
        direct_tolerances=(0.025, 0.03),
        gait_minimums=(0.08, 0.06, 0.1),
        current_request_id=7,
        publish_command=lambda v: sent.append(v) or v,
        finish=lambda *_: pytest.fail('heading correction terminated before executing'),
    )
    MODULE.ElderCareNavigationExecutor.update_grasp_adjustment(node, 1.0)
    assert sent[-1][:2] == (0.0, 0.0)
    assert sent[-1][2] * heading_error > 0.0


def test_precision_deadline_stops_between_odometry_updates():
    odom = Odometry()
    odom.pose.pose.orientation.w = 1.0
    odom.header.stamp.sec = 1
    goal = valid_goal().pose
    goal.pose.position.x = 0.04
    clock_ns, sent = [1_000_000_000], []
    node = SimpleNamespace(
        latest_odometry=odom,
        docking_goal=goal,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=clock_ns[0])),
        grasp_adjust_start_pose=None,
        grasp_adjust_commanded_at=0.0,
        grasp_adjust_braking=False,
        grasp_adjust_pulses=0,
        grasp_adjust_max_motion=0.08,
        grasp_adjust_stop_motion=0.012,
        grasp_adjust_min_motion=0.007,
        grasp_adjust_pulse_seconds=0.12,
        docking_limits=(0.2, 0.12, 0.5),
        direct_tolerances=(0.025, 0.03),
        gait_minimums=(0.08, 0.06, 0.1),
        current_request_id=7,
        publish_command=lambda v: sent.append(v) or v,
        finish=lambda *_: pytest.fail('deadline should brake before waiting for stable feedback'),
        docking_stable_linear_speed=0.02,
        docking_stable_angular_speed=0.05,
        docking_stable_since=0.0,
        docking_stable_seconds=1.5,
    )
    MODULE.ElderCareNavigationExecutor.update_grasp_adjustment(node, 1.0)
    assert sent[-1][0] > 0.0
    # The ROS clock advances, while the measured odometry sample is unchanged.
    clock_ns[0] += 125_000_000
    MODULE.ElderCareNavigationExecutor.update_grasp_adjustment(node, 1.125)
    assert sent[-1] == (0.0, 0.0, 0.0) and node.grasp_adjust_braking


@pytest.mark.parametrize('final_progress,succeeds', [(0.010, True), (0.006, False)])
@pytest.mark.parametrize('first_progress', [0.002, 0.005])
def test_precision_partial_step_can_complete_one_more_pulse_without_lowering_gate(
    final_progress, succeeds, first_progress
):
    initial = Odometry().pose.pose
    initial.orientation.w = 1.0
    odom = Odometry()
    odom.pose.pose.orientation.w = 1.0
    odom.pose.pose.position.x = first_progress
    odom.header.stamp.sec = 4
    goal = valid_goal().pose
    goal.pose.position.x = 0.04
    sent, finished = [], []
    node = SimpleNamespace(
        latest_odometry=odom,
        docking_goal=goal,
        get_clock=clock_from_odometry(odom),
        grasp_adjust_start_pose=initial,
        grasp_adjust_commanded_at=1.0,
        grasp_adjust_commanded_stamp=1.0,
        grasp_adjust_braking=True,
        grasp_adjust_pulses=1,
        grasp_adjust_max_motion=0.08,
        grasp_adjust_stop_motion=0.012,
        grasp_adjust_min_motion=0.007,
        grasp_adjust_pulse_seconds=0.16,
        docking_limits=(0.2, 0.12, 0.5),
        direct_tolerances=(0.025, 0.03),
        gait_minimums=(0.08, 0.06, 0.1),
        current_request_id=7,
        publish_command=lambda v: sent.append(v) or v,
        finish=lambda *a: finished.append(a),
        docking_stable_linear_speed=0.02,
        docking_stable_angular_speed=0.05,
        docking_stable_since=1.0,
        docking_stable_seconds=1.5,
    )
    MODULE.ElderCareNavigationExecutor.update_grasp_adjustment(node, 4.0)
    assert not finished and not node.grasp_adjust_braking
    assert sent[-1] == (0.0, 0.0, 0.0)
    MODULE.ElderCareNavigationExecutor.update_grasp_adjustment(node, 4.1)
    assert sent[-1][0] > 0.0 and node.grasp_adjust_pulses == 2
    odom.pose.pose.position.x = final_progress
    odom.header.stamp.sec = 7
    MODULE.ElderCareNavigationExecutor.update_grasp_adjustment(node, 7.0)
    MODULE.ElderCareNavigationExecutor.update_grasp_adjustment(node, 8.6)
    assert (finished[-1][1] == NavigationStatus.SUCCEEDED) == succeeds
    assert node.grasp_adjust_pulses == 2  # no unbounded retry for a subthreshold step


@pytest.mark.parametrize('active', [False, True])
def test_precision_commands_and_stops_use_same_registered_bridge_without_smoothing(active):
    normal, precision = [], []
    node = SimpleNamespace(
        execution_clock=SimpleNamespace(paused=False, now=lambda: 1.0),
        command_mode='move',
        grasp_adjust_active=active,
        command_mode_for=MODULE.ElderCareNavigationExecutor.command_mode_for,
        command_publisher=SimpleNamespace(publish=normal.append),
        precision_command_publisher=SimpleNamespace(publish=precision.append),
    )
    MODULE.ElderCareNavigationExecutor.publish_command(node, (0.08, 0.0, 0.0))
    MODULE.ElderCareNavigationExecutor.publish_command(node, (0.0, 0.0, 0.0))
    assert [m.linear.x for m in normal] == ([0.0, 0.0] if active else [0.08, 0.0])
    assert [m.linear.x for m in precision] == ([0.08, 0.0] if active else [])


@pytest.mark.parametrize('physical_stop', [False, True])
@pytest.mark.parametrize('docking', [False, True])
@pytest.mark.parametrize('moving', [False, True])
def test_physical_docking_keeps_normal_smoothing_for_moves_and_stops(
    physical_stop, docking, moving
):
    normal, precision = [], []
    node = SimpleNamespace(
        execution_clock=SimpleNamespace(paused=False, now=lambda: 1.0),
        command_mode='move',
        require_physical_stop=physical_stop,
        docking_goal=valid_goal().pose if docking else None,
        command_mode_for=MODULE.ElderCareNavigationExecutor.command_mode_for,
        last_motion_command=(0.08, 0.0, 0.0),
        command_publisher=SimpleNamespace(publish=normal.append),
        precision_command_publisher=SimpleNamespace(publish=precision.append),
    )
    values = (0.08, 0.0, 0.0) if moving else (0.0, 0.0, 0.0)
    assert MODULE.ElderCareNavigationExecutor.publish_command(node, values) == values
    assert [(message.linear.x, message.linear.y, message.angular.z) for message in normal] == [
        values
    ]
    assert not precision


def test_direct_alignment_finishes_turning_before_table_approach():
    current = valid_goal().pose.pose
    final = copy.deepcopy(current)
    final.position.x = 0.4
    final.orientation.z = math.sin(0.1 / 2)
    final.orientation.w = math.cos(0.1 / 2)
    limits, tolerances = (0.25, 0.15, 0.4), (0.025, 0.04)
    command, reached = MODULE.docking_command(
        current, final, limits, tolerances, align_before_translation=True
    )
    assert not reached and command[:2] == (0.0, 0.0) and command[2] > 0.0
    legacy, _ = MODULE.docking_command(current, final, limits, tolerances)
    assert legacy[0] > 0.0
    current.orientation = copy.deepcopy(final.orientation)
    aligned, _ = MODULE.docking_command(
        current, final, limits, tolerances, align_before_translation=True
    )
    assert aligned[0] > 0.0 and aligned[2] == 0.0


@pytest.mark.parametrize('direction', [-1.0, 1.0])
@pytest.mark.parametrize('limit', [0.06, 0.12])
def test_direct_lateral_correction_uses_configured_range_without_small_heading_turns(
    direction, limit
):
    current = valid_goal().pose.pose
    final = copy.deepcopy(current)
    final.position.y += direction * 0.08
    final.orientation.z, final.orientation.w = math.sin(0.04), math.cos(0.04)
    values, reached = MODULE.docking_command(
        current,
        final,
        (0.25, limit, 1.0),
        (0.04, 0.12),
        (0.08, 0.12, 0.15),
        align_before_translation=True,
        terminal_lateral_limit=limit,
    )
    assert values == pytest.approx((0.0, direction * limit, 0.0))
    assert not reached


@pytest.mark.parametrize('offset,axis', [((0.15, 0.08), 0), ((0.05, -0.10), 1)])
def test_direct_can_correct_one_translation_axis_at_a_time(offset, axis):
    current = valid_goal().pose.pose
    final = copy.deepcopy(current)
    final.position.x += offset[0]
    final.position.y += offset[1]
    final.orientation.z, final.orientation.w = math.sin(0.04), math.cos(0.04)
    values, reached = MODULE.docking_command(
        current,
        final,
        (0.25, 0.12, 1.0),
        (0.04, 0.12),
        (0.08, 0.12, 0.6),
        align_before_translation=True,
        terminal_lateral_limit=0.12,
        separate_translation_axes=True,
    )
    assert values[axis] * offset[axis] > 0.0
    assert values[1 - axis] == values[2] == 0.0 and not reached


def test_direct_axis_selection_clears_cross_track_before_approaching_the_table():
    current = valid_goal().pose.pose
    final = copy.deepcopy(current)
    final.position.x += 0.5
    final.position.y += 0.12
    axis = MODULE.docking_translation_axis(current, final, 0.08)
    command, reached = MODULE.docking_command(
        current,
        final,
        (0.2, 0.16, 0.35),
        (0.08, 0.12),
        (0.1, 0.1, 0.15),
        separate_translation_axes=True,
        translation_axis=axis,
    )
    assert axis == 1 and command[0] == command[2] == 0.0
    assert command[1] > 0.0 and not reached


@pytest.mark.parametrize('axis', [0, 1])
def test_direct_keeps_its_axis_when_the_other_error_becomes_larger(axis):
    current = valid_goal().pose.pose
    final = copy.deepcopy(current)
    final.position.x += 0.09 if axis == 0 else 0.15
    final.position.y += 0.15 if axis == 0 else 0.09
    assert MODULE.docking_translation_axis(current, final, 0.08, axis) == axis
    if axis == 0:
        current.position.x = final.position.x - 0.03
    else:
        current.position.y = final.position.y - 0.03
    assert MODULE.docking_translation_axis(current, final, 0.08, axis) == 1 - axis


@pytest.mark.parametrize('motion,expected', [((0.1, 0.0, 0.0), 0.04), ((-0.1, 0.0, 0.0), 0.0)])
def test_single_axis_direct_reuses_only_direction_qualified_stop_recoil(
    monkeypatch, motion, expected
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.active_docking_mode = NavigationGoal.DIRECT
    node.direct_align_before_translation = node.direct_separate_axes = True
    node.require_physical_stop = True
    node.latest_control = stopped_physical_control()
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x - 0.2
    node.docking_capture_bias = (0.04, 0.0, 0.0)
    node.docking_bias_motion = motion
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert node.docking_drive_bias == pytest.approx((expected, 0.0, 0.0))
    assert commands[-1][0] > 0.0 and not finished
    assert node.active_docking_tolerances == (0.08, 0.10)


@pytest.mark.parametrize('align_heading', [True, False])
def test_transit_turn_minimum_is_independent_of_direct_fine_tuning(monkeypatch, align_heading):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.active_docking_mode = NavigationGoal.TRANSIT
    node.transit_use_pose_stop = True
    node.transit_align_heading = align_heading
    node.require_physical_stop = True
    node.latest_control = stopped_physical_control()
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.physical_stop_since = None
    node.transit_min_angular = 0.45
    node.direct_min_angular = 0.1
    node.docking_near_angular_limit = 0.5
    node.latest_odometry.pose.pose.orientation.z = math.sin(0.13)
    node.latest_odometry.pose.pose.orientation.w = math.cos(0.13)
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert commands[-1] == pytest.approx((0.0, 0.0, -0.45 if align_heading else 0.0))
    assert not finished


def test_direct_turn_uses_effective_minimum_without_changing_path_turn_minimum(monkeypatch):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.active_docking_mode = NavigationGoal.DIRECT
    node.direct_align_before_translation = True
    node.direct_min_angular = 0.6
    node.direct_limits = node.docking_limits = (0.25, 0.12, 1.0)
    node.docking_near_angular_limit = 1.0
    node.active_docking_tolerances = (0.04, 0.12)
    node.latest_odometry.pose.pose.orientation.z = math.sin(0.1)
    node.latest_odometry.pose.pose.orientation.w = math.cos(0.1)
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert commands[-1] == pytest.approx((0.0, 0.0, -0.6)) and not finished
    assert node.gait_minimums[2] == 0.1


@pytest.mark.parametrize('axis,direction', [(0, 1.0), (0, -1.0), (1, 1.0), (1, -1.0)])
def test_direct_near_goal_keeps_effective_single_axis_commands(monkeypatch, axis, direction):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.active_docking_mode = NavigationGoal.DIRECT
    node.direct_align_before_translation = node.direct_separate_axes = True
    node.direct_min_forward, node.direct_min_lateral, node.direct_min_angular = 0.4, 0.3, 1.0
    node.direct_limits = node.docking_limits = (0.4, 0.3, 1.0)
    node.active_docking_tolerances = (0.04, 0.12)
    pose, goal = node.latest_odometry.pose.pose, node.docking_goal.pose
    pose.position.x, pose.position.y = goal.position.x, goal.position.y
    if axis == 0:
        pose.position.x -= direction * 0.06
    else:
        pose.position.y -= direction * 0.06
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    expected = [0.0, 0.0, 0.0]
    expected[axis] = direction * node.direct_limits[axis]
    assert commands[-1] == pytest.approx(expected) and not finished
    assert node.active_docking_tolerances == (0.04, 0.12)


@pytest.mark.parametrize(
    'invalid',
    [
        None,
        'stale',
        'future',
        'gait',
        'drift',
        'yaw',
        'tilt',
        'missing_tilt',
        'parking',
        'mode',
        'short',
    ],
)
def test_navigation_axis_transition_uses_pose_history_but_never_proves_grasp_stop(
    monkeypatch, invalid
):
    node, now, _, _ = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 10.0)
    node.require_physical_stop = True
    node.direct_separate_axes = True
    node.active_docking_mode = NavigationGoal.DIRECT
    node.latest_control_at = 10.0
    node.latest_control = dict(
        stopped_physical_control(),
        standing=False,
        root_speed_mps=0.08,
        root_tilt_deg=1.0,
        gait_amplitude=0.0,
    )
    node.latest_odometry.twist.twist.linear.x = 0.08
    node.docking_pose_samples = []
    for index in range(11):
        pose = copy.deepcopy(node.latest_odometry.pose.pose)
        pose.position.x += 0.01 * math.sin(index)
        node.docking_pose_samples.append((index / 10.0, pose))
    if invalid == 'stale':
        node.latest_control_at = 9.5
    elif invalid == 'future':
        node.latest_control_at = 10.1
    elif invalid == 'gait':
        node.latest_control['gait_amplitude'] = 5.0
    elif invalid == 'drift':
        node.docking_pose_samples[-1][1].position.x += 0.05
    elif invalid == 'yaw':
        q = node.docking_pose_samples[-1][1].orientation
        q.z, q.w = math.sin(0.1), math.cos(0.1)
    elif invalid == 'tilt':
        node.latest_control['root_tilt_deg'] = 4.0
    elif invalid == 'missing_tilt':
        node.latest_control.pop('root_tilt_deg')
    elif invalid == 'parking':
        node.parking_region = {'center': []}
    elif invalid == 'mode':
        node.active_docking_mode = NavigationGoal.RETREAT
    elif invalid == 'short':
        node.docking_pose_samples = node.docking_pose_samples[-3:]
    assert MODULE.navigation_pose_is_quiet(node) is (invalid is None)
    assert not MODULE.docking_motion_is_stable(node)
    assert not MODULE.physical_handoff_is_ready(node, 10.0)


@pytest.mark.parametrize(
    'mode,enabled,finishes',
    [
        (NavigationGoal.TRANSIT, True, True),
        (NavigationGoal.TRANSIT, False, False),
        (NavigationGoal.TARGET, True, False),
        (NavigationGoal.DIRECT, True, False),
    ],
)
def test_only_opted_in_intermediate_waypoint_can_finish_without_arm_handoff(
    monkeypatch, mode, enabled, finishes
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    now[0] = 4.0
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.active_docking_mode = mode
    node.transit_use_pose_stop = enabled
    node.direct_separate_axes = True
    node.latest_control = dict(
        stopped_physical_control(),
        standing=False,
        root_speed_mps=0.08,
        root_tilt_deg=1.0,
        gait_amplitude=0.0,
    )
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.latest_odometry.twist.twist.linear.x = 0.08
    node.physical_stop_since = None
    node.docking_captured = True
    node.docking_capture_since = 1.0
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert bool(finished) is finishes
    assert commands[-1] == (0.0, 0.0, 0.0)
    assert not MODULE.physical_handoff_is_ready(node, now[0])
    if finishes:
        assert finished[-1][1] == NavigationStatus.SUCCEEDED
        assert 'Intermediate navigation' in finished[-1][2]


@pytest.mark.parametrize('offset', [0.04, 0.08, 0.11])
def test_coarse_intermediate_waypoint_stops_at_real_goal_instead_of_chasing_recoil_bias(
    monkeypatch,
    offset,
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = node.transit_use_pose_stop = True
    node.active_docking_mode = NavigationGoal.TRANSIT
    node.active_docking_tolerances = (0.12, 0.15)
    node.latest_control = dict(stopped_physical_control(), standing=False, root_speed_mps=0.08)
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x + offset
    node.latest_odometry.twist.twist.linear.x = -0.08
    node.command_mode = 'move'
    node.docking_capture_bias = node.docking_drive_bias = (0.06, 0.0, 0.0)
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert node.docking_captured and commands[-1] == (0.0, 0.0, 0.0) and not finished
    assert node.docking_drive_bias == (0.0, 0.0, 0.0)


@pytest.mark.parametrize('heading,expected', [(0.08, 0.48), (-0.08, -0.48), (0.20, 1.0)])
def test_direct_heading_feedback_can_correct_gait_drift_while_advancing(heading, expected):
    current = valid_goal().pose.pose
    final = copy.deepcopy(current)
    final.position.x += 0.15
    final.orientation.z, final.orientation.w = math.sin(heading / 2), math.cos(heading / 2)
    values, reached = MODULE.docking_command(
        current,
        final,
        (0.4, 0.3, 1.0),
        (0.04, 0.12),
        (0.4, 0.3, 0.15),
        terminal_forward_limit=0.4,
        terminal_lateral_limit=0.3,
        terminal_angular_limit=1.0,
        separate_translation_axes=True,
        rotation_minimum=1.0,
        yaw_gain=6.0,
    )
    assert values == pytest.approx((0.4, 0.0, expected)) and not reached


def test_table_approach_uses_current_heading_instead_of_trailing_average():
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    node.active_docking_mode = NavigationGoal.DIRECT
    node.direct_align_before_translation = True
    node.active_docking_tolerances = (0.025, 0.04)
    node.latest_odometry.pose.pose.position.x = 0.0
    node.latest_odometry.pose.pose.orientation.z = math.sin(0.15 / 2)
    node.latest_odometry.pose.pose.orientation.w = math.cos(0.15 / 2)
    old_pose = copy.deepcopy(node.latest_odometry.pose.pose)
    old_pose.orientation.z, old_pose.orientation.w = 0.0, 1.0
    node.docking_pose_samples = [(index / 10.0, old_pose) for index in range(11)]
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert commands[-1][:2] == (0.0, 0.0) and commands[-1][2] < 0.0
    assert not finished


@pytest.mark.parametrize(
    'mode,enabled,precise',
    [
        (NavigationGoal.DIRECT, True, True),
        (NavigationGoal.DIRECT, False, False),
        (NavigationGoal.TARGET, True, False),
        (NavigationGoal.RETREAT, True, False),
        (NavigationGoal.CLEARANCE, True, True),
        (NavigationGoal.CLEARANCE, False, True),
    ],
)
def test_table_approach_move_and_stop_share_the_selected_velocity_channel(mode, enabled, precise):
    normal, precision = [], []
    node = SimpleNamespace(
        execution_clock=SimpleNamespace(paused=False, now=lambda: 1.0),
        command_mode='move',
        active_docking_mode=mode,
        direct_precision_control=enabled,
        last_motion_command=(0.08, 0.0, 0.0),
        grasp_adjust_active=False,
        command_mode_for=MODULE.ElderCareNavigationExecutor.command_mode_for,
        command_publisher=SimpleNamespace(publish=normal.append),
        precision_command_publisher=SimpleNamespace(publish=precision.append),
    )
    MODULE.ElderCareNavigationExecutor.publish_command(node, (0.08, 0.0, 0.0))
    MODULE.ElderCareNavigationExecutor.publish_command(node, (0.0, 0.0, 0.0))
    assert [m.linear.x for m in normal] == ([0.0, 0.0] if precise else [0.08, 0.0])
    assert [m.linear.x for m in precision] == ([0.08, 0.0] if precise else [])


def test_precision_corrects_measured_forward_recoil_even_after_turning_only():
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    node.require_physical_stop = True
    node.active_docking_mode = NavigationGoal.DIRECT
    node.direct_precision_control = True
    node.direct_align_before_translation = True
    node.command_mode = 'stop'
    node.latest_control = stopped_physical_control()
    node.latest_control_at = MODULE.time.monotonic()
    node.active_docking_tolerances = (0.025, 0.04)
    node.docking_capture_bias = (0.04, 0.0, 0.0)
    node.docking_bias_motion = (0.0, 0.0, 0.1)
    node.docking_drive_bias = None
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert node.docking_drive_bias == (0.04, 0.0, 0.0)
    assert commands[-1][0] < 0.0
    assert not finished


@pytest.mark.parametrize('fore', [0.0, -0.03, -0.04, -0.05, -0.06, -0.08])
def test_calibrated_lateral_approach_does_not_add_uncalibrated_fore_correction(fore):
    node, commands, finished = parking_test_node()
    node.docking_captured = False
    node.parking_axis = None
    node.parking_region.update(
        center=[0.1, 0.4, 0.0],
        stop_tail_body=[0.074, 0.0012, 0.0026],
        approach_speed=0.3,
        approach_forward_speed=fore,
        validated_support_phases=[0],
    )
    node.latest_control.update(gait_phase=27, gait_cycle_steps=60, gait_amplitude=1.0)
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.0)
    assert not finished
    assert commands[-1][0] == fore
    assert commands[-1][1] == 0.3


@pytest.mark.parametrize('distance, expected', [(1.0, -0.25), (0.15, -0.12)])
def test_configured_retreat_speed_still_slows_near_clearance_goal(distance, expected):
    current = valid_goal().pose.pose
    target = valid_goal().pose.pose
    target.position.x = -distance
    values, reached = MODULE.retreat_docking_command(
        current,
        target,
        (0.25, 0.12, 1.0),
        (0.1, 0.25),
        (0.08, 0.06, 0.6),
        maximums=(0.25, 0.06, 0.20),
    )
    assert values == pytest.approx((expected, 0.0, 0.0))
    assert not reached


def test_moving_heading_window_does_not_widen_final_grasp_region(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    node, commands, finished = parking_test_node()
    node.docking_captured = False
    node.parking_heading_aligned = node.parking_translation_started = True
    node.parking_axis = 0
    node.parking_start_pose = (-0.4, 0.0, 0.0)
    node.parking_moving_yaw_tolerance = 0.12
    node.parking_yaw_gain_scale = 3.0
    node.latest_control.update(gait_phase=27, gait_cycle_steps=60, gait_amplitude=40.0)
    node.parking_region.update(
        approach_angular_bias=0.04,
        approach_yaw_gain=1.2,
        support_tail_models={'0': [0.058, -0.018, -0.003], '30': [0.070, -0.021, 0.029]},
    )
    pose = node.latest_odometry.pose.pose
    pose.position.x = -0.3
    pose.orientation.z, pose.orientation.w = math.sin(0.07 / 2), math.cos(0.07 / 2)
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.0)
    assert not node.docking_captured and not finished
    assert commands[-1][0] == 0.08 and commands[-1][2] < 0
    node.docking_captured = True
    pose.position.x = 0.0
    node.latest_control['gait_amplitude'] = 0.0
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 4.0)
    assert finished[-1][1] == NavigationStatus.FAILED
    assert commands[-1] == (0.0, 0.0, 0.0)


@pytest.mark.parametrize('lateral_error', [-0.20, 0.20])
def test_parking_cross_track_limit_corrects_drift_without_changing_approach_speed(
    monkeypatch, lateral_error
):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    node, commands, finished = parking_test_node()
    node.docking_captured = False
    node.parking_heading_aligned = node.parking_translation_started = True
    node.parking_axis = 0
    node.parking_start_pose = (-0.4, 0.0, 0.0)
    node.parking_cross_speed_limit = 0.12
    node.latest_control.update(gait_phase=27, gait_cycle_steps=60, gait_amplitude=40.0)
    node.latest_odometry.pose.pose.position.x = -0.3
    node.latest_odometry.pose.pose.position.y = -lateral_error
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 3.0)
    assert commands[-1] == pytest.approx((0.08, math.copysign(0.12, lateral_error), 0.0))
    assert not node.docking_captured and not finished


@pytest.mark.parametrize(
    'distance,previous,attempts,expected',
    [(0.05, 0.08, 0, 0.08), (0.13, 0.08, 0, 0.0), (0.05, -0.08, 0, 0.0), (0.05, 0.08, 3, 0.0)],
)
def test_parking_sway_recovery_is_bounded_and_never_hands_off_while_moving(
    distance, previous, attempts, expected
):
    node, commands, finished = parking_test_node()
    node.latest_odometry.pose.pose.position.x = -distance
    node.latest_odometry.twist.twist.linear.x = 0.03
    node.latest_control['root_speed_mps'] = 0.03
    node.docking_goal = valid_goal().pose
    node.docking_position_tolerance = 0.12
    node.docking_capture_since = 1.0
    node.docking_stable_since = 0.0
    node.docking_recovery_attempts = attempts
    node.last_motion_command = (previous, 0.0, 0.0)
    node.publish_status = lambda *args: None
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 7.0)
    assert commands[-1] == (expected, 0.0, 0.0)
    assert node.docking_captured and not finished
    assert node.parking_region['half_width'] == [0.03, 0.03, 0.06]


def test_precision_recoil_can_settle_in_coarse_envelope_but_cannot_finish_there(monkeypatch):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    now[0] = 7.0
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.latest_control = dict(stopped_physical_control(), root_speed_mps=0.03)
    node.latest_odometry_at = node.latest_control_at = now[0]
    node.latest_odometry.twist.twist.linear.x = 0.03
    node.active_docking_mode = NavigationGoal.DIRECT
    node.active_docking_tolerances = (0.025, 0.04)
    node.docking_position_tolerance = 0.12
    node.docking_captured = True
    node.docking_capture_since = 1.0
    node.docking_capture_pose = copy.deepcopy(node.latest_odometry.pose.pose)
    node.last_motion_command = (-0.08, 0.0, 0.0)
    node.publish_status = lambda *args: None
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert commands[-1] == (-0.08, 0.0, 0.0) and not finished
    now[0] = 7.2
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert commands[-1] == (0.0, 0.0, 0.0)
    now[0] = 8.3
    node.latest_odometry_at = node.latest_control_at = now[0]
    node.latest_odometry.twist.twist.linear.x = 0.0
    node.latest_control = stopped_physical_control()
    node.physical_stop_since = node.docking_stable_since = 7.2
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert not node.docking_captured and not finished
    assert node.active_docking_tolerances == (0.025, 0.04)


def test_position_recoil_compensation_keeps_configured_heading_capture_window(monkeypatch):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.latest_control = dict(stopped_physical_control(), root_speed_mps=0.03)
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.active_docking_mode = NavigationGoal.DIRECT
    node.direct_align_before_translation = True
    node.active_docking_tolerances = (0.10, 0.12)
    node.docking_drive_bias = node.docking_capture_bias = (0.04, 0.0, 0.0)
    node.command_mode = 'move'
    pose = node.latest_odometry.pose.pose
    pose.position.x = 0.35
    pose.orientation.z, pose.orientation.w = math.sin(0.08 / 2), math.cos(0.08 / 2)
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert node.docking_captured
    assert commands[-1] == (0.0, 0.0, 0.0) and not finished
    assert node.active_docking_tolerances == (0.10, 0.12)


@pytest.mark.parametrize(
    'enabled,parking,expected',
    [(True, None, -0.08), (False, None, None), (True, {'center': []}, None)],
)
def test_general_docking_recovery_uses_goal_feedback_without_reversing_parking(
    monkeypatch, enabled, parking, expected
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    now[0] = 7.0
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.latest_control = dict(stopped_physical_control(), root_speed_mps=0.03)
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.latest_odometry.twist.twist.linear.x = 0.03
    node.docking_captured = True
    node.docking_capture_since = 1.0
    node.last_motion_command = (0.08, 0.0, 0.0)
    node.settling_recovery_use_goal_direction = enabled
    node.parking_region = parking
    node.publish_status = lambda *args: None
    active = MODULE.ElderCareNavigationExecutor.update_settling_recovery(node, 7.0, (0.12, 0.15))
    assert active is (expected is not None)
    assert commands == ([(expected, 0.0, 0.0)] if expected is not None else [])
    assert not finished


@pytest.mark.parametrize(
    'offset,amplitude,since,retry',
    [
        (0.14, 0.0, 1.0, True),
        (0.01, 0.0, 1.0, False),
        (0.14, 5.0, 1.0, False),
        (0.14, 0.0, 3.0, False),
    ],
)
def test_recoil_outside_goal_resumes_navigation_without_accepting_body_sway(
    monkeypatch, offset, amplitude, since, retry
):
    node, now, commands, finished = docking_node_at_valid_but_outside_internal_capture()
    now[0] = 4.0
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    node.require_physical_stop = True
    node.latest_control = dict(
        stopped_physical_control(),
        standing=False,
        root_speed_mps=0.04,
        gait_amplitude=amplitude,
    )
    node.physical_stop_since = None
    node.latest_control_at = node.latest_odometry_at = now[0]
    node.active_docking_mode = NavigationGoal.DIRECT
    node.active_docking_tolerances = (0.04, 0.12)
    node.latest_odometry.pose.pose.position.x = node.docking_goal.pose.position.x + offset
    node.docking_captured = True
    node.docking_capture_since = since
    node.docking_capture_was_moving = True
    node.docking_capture_pose = copy.deepcopy(node.docking_goal.pose)
    MODULE.ElderCareNavigationExecutor.update_docking(node)
    assert node.docking_captured is not retry
    assert commands[-1] == (0.0, 0.0, 0.0) and not finished
    if retry:
        assert node.docking_capture_bias == pytest.approx((0.06, 0.0, 0.0))
        assert node.docking_attempts == 1
    assert node.active_docking_tolerances == (0.04, 0.12)


@pytest.mark.parametrize('lateral', [-0.06, 0.06])
def test_measured_entry_uses_one_forward_pass_with_bounded_cross_correction(lateral):
    node, commands, finished = parking_test_node()
    node.parking_region.update(capture_policy='measured_forward', approach_speed=0.2)
    node.latest_odometry.pose.pose.position.x = -0.5
    node.latest_odometry.pose.pose.position.y = lateral
    pose = node.latest_odometry.pose.pose
    MODULE.ElderCareNavigationExecutor.update_measured_forward_entry(
        node, 3.0, pose, (-0.5, lateral, 0.0)
    )
    assert commands == [(0.2, -math.copysign(0.12, lateral), 0.0)]
    assert not finished


@pytest.mark.parametrize('pose', [(-0.075, 0.0, 0.0), (-0.3, 0.121, 0.0), (-0.3, 0.0, 0.201)])
def test_measured_entry_capture_or_envelope_exit_stops_instead_of_reversing(pose):
    node, commands, finished = parking_test_node()
    node.parking_region.update(capture_policy='measured_forward', approach_speed=0.2)
    node.docking_captured = False
    MODULE.ElderCareNavigationExecutor.update_measured_forward_entry(
        node, 3.0, node.latest_odometry.pose.pose, pose
    )
    assert commands == [(0.0, 0.0, 0.0)]
    assert node.docking_captured
    assert not finished


def test_measured_entry_never_restarts_with_a_settling_pulse():
    node, commands, finished = parking_test_node()
    node.parking_region.update(capture_policy='measured_forward', approach_speed=0.2)
    node.docking_capture_since = 0.0
    node.docking_stable_since = 0.0
    node.latest_control['root_speed_mps'] = 0.03
    MODULE.ElderCareNavigationExecutor.update_parking_region(node, 8.0)
    assert commands == [(0.0, 0.0, 0.0)]
    assert not finished


@pytest.mark.parametrize('mode', [NavigationGoal.FACE_TABLE, NavigationGoal.CENTER_TURN])
def test_table_facing_mode_does_not_accept_the_coarse_navigation_heading_tolerance(mode):
    node, commands, finished = bounded_entry_node(mode)
    node.docking_goal.pose.orientation.z = math.sin(0.05)
    node.docking_goal.pose.orientation.w = math.cos(0.05)
    MODULE.ElderCareNavigationExecutor.update_bounded_entry_motion(node, 1.0)
    assert commands == [(0.0, 0.0, 0.15)]
    assert not finished


def test_table_facing_turn_cannot_drift_more_than_twelve_centimetres():
    node, commands, finished = bounded_entry_node(NavigationGoal.FACE_TABLE)
    node.bounded_motion_start = copy.deepcopy(node.latest_odometry.pose.pose)
    node.latest_odometry.pose.pose.position.x += 0.121
    MODULE.ElderCareNavigationExecutor.update_bounded_entry_motion(node, 1.0)
    assert commands == [(0.0, 0.0, 0.0)]
    assert finished[0][1] == NavigationStatus.FAILED


@pytest.mark.parametrize('mode', [NavigationGoal.FACE_TABLE, NavigationGoal.CENTER_TURN])
def test_table_heading_already_within_five_degrees_waits_for_stop_without_restarting_turn(
    monkeypatch, mode
):
    node, commands, finished = bounded_entry_node(mode)
    node.docking_goal.pose.orientation.z = math.sin(0.084 / 2)
    node.docking_goal.pose.orientation.w = math.cos(0.084 / 2)
    monkeypatch.setattr(MODULE, 'docking_motion_is_stable', lambda _n: False)
    MODULE.ElderCareNavigationExecutor.update_bounded_entry_motion(node, 1.0)
    assert node.docking_captured and commands == [(0.0, 0.0, 0.0)]
    assert not finished
    monkeypatch.setattr(MODULE, 'docking_motion_is_stable', lambda _n: True)
    for now in (2.0, 3.1):
        MODULE.ElderCareNavigationExecutor.update_bounded_entry_motion(node, now)
    assert finished[-1][1] == NavigationStatus.SUCCEEDED
    assert all(command == (0.0, 0.0, 0.0) for command in commands)


@pytest.mark.parametrize('direction', [-1, 1])
@pytest.mark.parametrize('final_error', [0.05, 0.084, 0.10])
def test_large_central_turn_brakes_early_but_keeps_strict_final_heading(
    monkeypatch, direction, final_error
):
    node, commands, finished = bounded_entry_node(NavigationGoal.CENTER_TURN)
    node.require_physical_stop = True
    goal_yaw = direction * 0.5
    node.docking_goal.pose.orientation.z = math.sin(goal_yaw / 2)
    node.docking_goal.pose.orientation.w = math.cos(goal_yaw / 2)
    MODULE.ElderCareNavigationExecutor.update_bounded_entry_motion(node, 1.0)
    assert commands[-1] == (0.0, 0.0, direction * 0.6)
    pose = node.latest_odometry.pose.pose
    yaw = goal_yaw - direction * 0.08
    pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    monkeypatch.setattr(MODULE, 'docking_motion_is_stable', lambda _n: False)
    MODULE.ElderCareNavigationExecutor.update_bounded_entry_motion(node, 2.0)
    assert node.docking_captured and commands[-1] == (0.0, 0.0, 0.0)
    assert not finished
    yaw = goal_yaw + direction * final_error
    pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    monkeypatch.setattr(MODULE, 'docking_motion_is_stable', lambda _n: True)
    monkeypatch.setattr(MODULE, 'physical_handoff_is_ready', lambda *_a: True)
    MODULE.ElderCareNavigationExecutor.update_bounded_entry_motion(node, 3.0)
    if final_error <= MODULE.TABLE_FACING_TOLERANCE:
        assert finished[-1][1] == NavigationStatus.SUCCEEDED
    else:
        assert not finished and node.docking_attempts == 1


def test_direct_backs_away_before_lateral_table_lane_alignment():
    current = valid_goal().pose.pose
    final = copy.deepcopy(current)
    final.position.x -= 0.5
    final.position.y -= 0.7
    assert MODULE.docking_translation_axis(current, final, 0.08) == 0
    current.position.x = final.position.x
    assert MODULE.docking_translation_axis(current, final, 0.08, 0) == 1
    current.position.x += 0.06
    assert MODULE.docking_translation_axis(current, final, 0.08, 1) == 1


def test_central_arrival_turns_while_approaching_without_reverse_or_standing_dwell():
    goal = valid_goal().pose.pose
    goal.position.x, goal.position.y = 0.60, -1.45
    goal.orientation.z, goal.orientation.w = math.sin(-math.pi / 4), math.cos(-math.pi / 4)
    actual = copy.deepcopy(goal)
    actual.position.x, actual.position.y = 0.20, -0.80
    actual.orientation.z, actual.orientation.w = math.sin(-0.4), math.cos(-0.4)
    values, captured = MODULE.transit_arrival_command(actual, goal, 0.30)
    assert values[0] > 0 and values[2] < 0
    assert abs(values[1]) <= 0.12 and abs(values[2]) <= 0.60
    assert not captured


def test_central_arrival_does_not_brake_twenty_centimetres_short_of_the_turning_area():
    goal = valid_goal().pose.pose
    goal.position.x, goal.position.y = 0.60, -1.45
    goal.orientation.z, goal.orientation.w = math.sin(-math.pi / 4), math.cos(-math.pi / 4)
    actual = copy.deepcopy(goal)
    actual.position.y += 0.19
    values, captured = MODULE.transit_arrival_command(actual, goal, 0.30)
    assert not captured and values[0] >= 0.08
    actual.position.y = goal.position.y + 0.07
    assert MODULE.transit_arrival_command(actual, goal, 0.30) == ((0.0, 0.0, 0.0), True)
    actual.position.x = goal.position.x + 0.06
    actual.position.y = goal.position.y + 0.01
    values, captured = MODULE.transit_arrival_command(actual, goal, 0.30)
    assert not captured and values[1] < -0.10


def test_precision_arrival_corrects_overshoot_before_its_single_stop():
    goal = valid_goal().pose.pose
    actual = copy.deepcopy(goal)
    actual.position.x += 0.07
    values, captured = MODULE.transit_arrival_command(actual, goal, 0.30, 0.04, 0.03, True)
    assert values[0] < 0 and not captured
    actual.position.x = goal.position.x - 0.07
    values, captured = MODULE.transit_arrival_command(actual, goal, 0.30, 0.04, 0.03, True)
    assert values[0] > 0 and not captured
    actual.position.x = goal.position.x - 0.02
    assert MODULE.transit_arrival_command(actual, goal, 0.30, 0.04, 0.03, True) == (
        (0.0, 0.0, 0.0),
        True,
    )


def test_tight_arrival_heading_keeps_correcting_inside_the_old_deadband():
    goal = valid_goal().pose.pose
    actual = copy.deepcopy(goal)
    actual.orientation.z, actual.orientation.w = math.sin(0.012), math.cos(0.012)
    values, captured = MODULE.transit_arrival_command(actual, goal, 0.30, 0.04, 0.015, True)
    assert not captured and values[2] < 0.0


def test_loaded_retreat_can_use_the_existing_precision_velocity_source():
    node = SimpleNamespace(
        active_docking_mode=NavigationGoal.RETREAT, retreat_precision_control=True
    )
    assert MODULE.ElderCareNavigationExecutor.uses_precision_control(node)
    node.retreat_precision_control = False
    assert not MODULE.ElderCareNavigationExecutor.uses_precision_control(node)


@pytest.mark.parametrize('phase', [0, 3, 35, 48, 59])
def test_arrival_captures_without_replaying_motion_to_wait_for_gait_phase(monkeypatch, phase):
    node, commands, finished = bounded_entry_node(NavigationGoal.TRANSIT)
    node.transit_tolerances = (0.30, math.radians(5))
    node.latest_control = {'gait_cycle_steps': 60, 'gait_phase': phase}
    node.last_motion_command = (0.08, 0.0, 0.0)
    original = SimpleNamespace(pose=copy.deepcopy(node.docking_goal))
    MODULE.ElderCareNavigationExecutor.update_transit_arrival(node, 1.0, original)
    assert node.transit_arrival_captured
    assert commands == [(0.0, 0.0, 0.0)]
    assert not finished
    monkeypatch.setattr(MODULE, 'physical_handoff_is_ready', lambda *_a: False)
    MODULE.ElderCareNavigationExecutor.update_transit_arrival(node, 2.0, original)
    assert not finished  # Removing phase gating must not bypass the real stop.


@pytest.mark.parametrize('error, succeeds', [(0.10, True), (0.13, False)])
def test_continuous_target_arrival_keeps_its_stricter_final_position_check(
    monkeypatch, error, succeeds
):
    node, commands, finished = bounded_entry_node(NavigationGoal.TARGET)
    node.docking_tolerances = (0.12, 0.15)
    node.transit_tolerances = (0.30, math.radians(5))
    original = SimpleNamespace(mode=NavigationGoal.TARGET, pose=copy.deepcopy(node.docking_goal))
    MODULE.ElderCareNavigationExecutor.update_transit_arrival(node, 1.0, original)
    assert node.transit_arrival_captured
    node.latest_odometry.pose.pose.position.x = error
    monkeypatch.setattr(MODULE, 'physical_handoff_is_ready', lambda *_a: True)
    MODULE.ElderCareNavigationExecutor.update_transit_arrival(node, 3.0, original)
    expected = NavigationStatus.SUCCEEDED if succeeds else NavigationStatus.FAILED
    assert finished[-1][1] == expected
    assert all(command == (0.0, 0.0, 0.0) for command in commands)


@pytest.mark.parametrize('failure', [None, 'position', 'heading'])
def test_arrival_does_not_retry_translation_or_large_heading_error(monkeypatch, failure):
    node, commands, finished = bounded_entry_node(NavigationGoal.TRANSIT)
    node.transit_tolerances = (0.30, math.radians(5))
    original = SimpleNamespace(pose=copy.deepcopy(node.docking_goal))
    MODULE.ElderCareNavigationExecutor.update_transit_arrival(node, 1.0, original)
    assert node.transit_arrival_captured and commands == [(0.0, 0.0, 0.0)]
    monkeypatch.setattr(MODULE, 'physical_handoff_is_ready', lambda *_a: False)
    MODULE.ElderCareNavigationExecutor.update_transit_arrival(node, 2.0, original)
    assert not finished
    if failure == 'position':
        node.latest_odometry.pose.pose.position.x = 0.31
    elif failure == 'heading':
        node.latest_odometry.pose.pose.orientation.z = math.sin(0.20)
        node.latest_odometry.pose.pose.orientation.w = math.cos(0.20)
    monkeypatch.setattr(MODULE, 'physical_handoff_is_ready', lambda *_a: True)
    MODULE.ElderCareNavigationExecutor.update_transit_arrival(node, 3.0, original)
    assert all(command == (0.0, 0.0, 0.0) for command in commands)
    expected = NavigationStatus.SUCCEEDED if failure is None else NavigationStatus.FAILED
    assert finished[-1][1] == expected


@pytest.mark.parametrize('mode', [NavigationGoal.TRANSIT, NavigationGoal.TARGET])
@pytest.mark.parametrize('straight', [False, True])
@pytest.mark.parametrize('endpoint_offset', [0.0, 0.30])
def test_continuous_arrival_only_takes_over_a_planned_straight_final_segment(
    monkeypatch, straight, endpoint_offset, mode
):
    node, commands, finished = bounded_entry_node(NavigationGoal.TRANSIT)
    node.current_request_id = 7
    node.execution_clock = SimpleNamespace(now=lambda: 5.0)
    node.path_started_at, node.path_timeout = 0.0, 100.0
    node.latest_odometry_at = node.latest_control_at = 100.0
    node.latest_control = {'state': 'running', 'hardware_ready': True}
    node.require_physical_stop = node.transit_continuous_arrival = True
    node.path_original = valid_goal()
    node.path_original.mode = mode
    node.target_continuous_arrival = True
    node.path_original.pose.pose.position.x = 0.5
    node.path_poses = [copy.deepcopy(node.path_original.pose) for _ in range(3)]
    node.path_poses[0].pose.position.x = 0.1
    node.path_poses[1].pose.position.x = 0.25
    node.path_poses[-1].pose.position.x -= endpoint_offset
    if not straight:
        node.path_poses[1].pose.position.y = 0.4
    node.path_index = 0
    node.path_limits, node.gait_minimums = (0.4, 0.5, 0.6), (0.08, 0.06, 0.15)
    node.path_lookahead, node.path_waypoint_tolerance, node.path_heading_tolerance = (
        0.45,
        0.10,
        0.35,
    )
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    arrival = Mock()
    monkeypatch.setattr(MODULE.ElderCareNavigationExecutor, 'update_transit_arrival', arrival)
    monkeypatch.setattr(
        MODULE, 'path_follow_command', lambda *_a, **_kw: ((0.2, 0.0, 0.0), 0, False)
    )
    MODULE.ElderCareNavigationExecutor.update_path_following(node)
    assert bool(arrival.call_count) is straight
    if not straight:
        assert commands == [(0.2, 0.0, 0.0)]
    assert not finished


@pytest.mark.parametrize('mode', [NavigationGoal.TRANSIT, NavigationGoal.TARGET])
def test_unjoinable_table_route_fails_without_starting_the_old_post_stop_docking(monkeypatch, mode):
    node, commands, finished = bounded_entry_node(NavigationGoal.TRANSIT)
    node.execution_clock = SimpleNamespace(now=lambda: 5.0)
    node.path_started_at, node.path_timeout = 0.0, 100.0
    node.latest_odometry_at = node.latest_control_at = 100.0
    node.latest_control = {'state': 'running', 'hardware_ready': True}
    node.require_physical_stop = node.transit_continuous_arrival = True
    node.path_original = valid_goal()
    node.path_original.mode = mode
    node.target_continuous_arrival = True
    node.path_original.pose.pose.position.x = 1.0
    endpoint = copy.deepcopy(node.path_original.pose)
    endpoint.pose.position.x = 0.0  # exceeds both planner and continuous join range
    node.path_poses, node.path_index = [endpoint], 0
    node.path_limits, node.gait_minimums = (0.4, 0.5, 0.6), (0.08, 0.06, 0.15)
    node.path_lookahead, node.path_waypoint_tolerance, node.path_heading_tolerance = 0.45, 0.1, 0.35
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    monkeypatch.setattr(
        MODULE, 'path_follow_command', lambda *_a, **_kw: ((0.0, 0.0, 0.0), 0, True)
    )
    MODULE.ElderCareNavigationExecutor.update_path_following(node)
    assert commands == [(0.0, 0.0, 0.0)]
    assert finished[-1][1] == NavigationStatus.FAILED
    assert 'no separate aiming stage' in finished[-1][2]


@pytest.mark.parametrize('direction', [-1, 1])
def test_arrival_prediction_anticipates_measured_turning_and_handles_yaw_wrap(direction):
    pose = valid_goal().pose.pose
    first = copy.deepcopy(pose)
    a, b = direction * (math.pi - 0.01), direction * (math.pi + 0.03)
    first.orientation.z, first.orientation.w = math.sin(a / 2), math.cos(a / 2)
    pose.orientation.z, pose.orientation.w = math.sin(b / 2), math.cos(b / 2)
    assert MODULE.arrival_yaw_tail([(1.0, first), (1.2, pose)]) == pytest.approx(direction * 0.07)
    assert MODULE.arrival_yaw_tail([(1.0, first), (1.05, pose)]) == 0.0
    assert MODULE.arrival_yaw_tail([(1.0, first), (1.5, pose)]) == 0.0
    assert MODULE.arrival_yaw_tail([]) == 0.0


@pytest.mark.parametrize('direction', [-1, 1])
def test_arrival_prediction_does_not_capture_a_pose_still_turning_away(direction):
    goal = valid_goal().pose.pose
    pose = copy.deepcopy(goal)
    yaw = direction * 0.025
    pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    values, captured = MODULE.transit_arrival_command(
        pose, goal, 0.30, 0.08, 0.03, True, yaw_tail=direction * 0.10
    )
    assert not captured and values[2] * direction < 0
    # If the measured turn is carrying a small error toward the target, brake early.
    yaw = direction * 0.06
    pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    assert MODULE.transit_arrival_command(
        pose, goal, 0.30, 0.08, 0.03, True, yaw_tail=-direction * 0.06
    ) == ((0.0, 0.0, 0.0), True)


def arrival_recoil_node(monkeypatch):
    node, commands, finished = bounded_entry_node(NavigationGoal.TRANSIT)
    node.transit_tolerances = (0.30, math.radians(5))
    node.publish_status = Mock()
    original = SimpleNamespace(pose=copy.deepcopy(node.docking_goal))
    MODULE.ElderCareNavigationExecutor.update_transit_arrival(node, 1.0, original)
    monkeypatch.setattr(MODULE, 'physical_handoff_is_ready', lambda *_a: True)
    pose = node.latest_odometry.pose.pose
    pose.orientation.z, pose.orientation.w = math.sin(-0.174 / 2), math.cos(-0.174 / 2)
    MODULE.ElderCareNavigationExecutor.update_transit_arrival(node, 5.0, original)
    assert node.arrival_heading_recovery['phase'] == 'turning' and not finished
    return node, original, commands, finished


def test_recorded_milk_recoil_gets_one_yaw_only_correction_then_a_new_stop(monkeypatch):
    node, original, commands, finished = arrival_recoil_node(monkeypatch)
    MODULE.ElderCareNavigationExecutor.update_transit_arrival(node, 5.1, original)
    assert commands[-1][:2] == (0.0, 0.0) and commands[-1][2] > 0
    pose = node.latest_odometry.pose.pose
    pose.orientation.z, pose.orientation.w = math.sin(-0.01 / 2), math.cos(-0.01 / 2)
    MODULE.ElderCareNavigationExecutor.update_transit_arrival(node, 6.0, original)
    assert commands[-1] == (0.0, 0.0, 0.0) and not finished
    monkeypatch.setattr(MODULE, 'physical_handoff_is_ready', lambda *_a: False)
    MODULE.ElderCareNavigationExecutor.update_transit_arrival(node, 7.0, original)
    assert not finished
    monkeypatch.setattr(MODULE, 'physical_handoff_is_ready', lambda *_a: True)
    MODULE.ElderCareNavigationExecutor.update_transit_arrival(node, 8.0, original)
    assert finished[-1][1] == NavigationStatus.SUCCEEDED


@pytest.mark.parametrize('limit', ['time', 'drift', 'rotation', 'position'])
def test_arrival_heading_recovery_stops_on_its_measured_budget(monkeypatch, limit):
    node, original, commands, finished = arrival_recoil_node(monkeypatch)
    pose = node.latest_odometry.pose.pose
    now = 6.0
    if limit == 'time':
        now = 17.1
    elif limit == 'drift':
        pose.position.x += 0.121
    elif limit == 'rotation':
        node.arrival_heading_recovery['travel_rad'] = 0.501
    else:
        node.transit_tolerances = (0.10, math.radians(5))
        pose.position.x += 0.11
    MODULE.ElderCareNavigationExecutor.update_transit_arrival(node, now, original)
    assert commands[-1] == (0.0, 0.0, 0.0)
    assert finished[-1][1] == NavigationStatus.FAILED


def test_arrival_second_heading_recoil_fails_instead_of_looping(monkeypatch):
    node, original, commands, finished = arrival_recoil_node(monkeypatch)
    node.arrival_heading_recovery['phase'] = 'stopping'
    MODULE.ElderCareNavigationExecutor.update_transit_arrival(node, 7.0, original)
    assert finished[-1][1] == NavigationStatus.FAILED
    assert commands[-1] == (0.0, 0.0, 0.0)
    assert node.arrival_heading_recovery['started_at'] == 5.0
