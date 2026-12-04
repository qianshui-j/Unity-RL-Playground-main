import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from nav_msgs.msg import Odometry

from eldercare_delivery.msg import NavigationGoal
from eldercare_delivery.navigation.executor import ElderCareNavigationExecutor
from eldercare_delivery.navigation.turn_hold import TurnHold, TurnHoldConfig


def test_feedback_opposes_world_drift_after_rotation_and_limits_vector_norm():
    hold = TurnHold(TurnHoldConfig(), (0, 0, 0), math.pi, 0.0, 'same')
    for i in range(1, 11):
        command, _ = hold.update((i * 0.016, i * 0.016, math.pi / 2), i * 0.1, 'same', 0.35)
    # West/south correction becomes backwards/left at a north-facing pose.
    assert command[0] < 0 < command[1]
    assert math.hypot(*command) <= 0.1 + 1e-12
    assert hold.heading == math.pi


def test_cycle_filter_ignores_zero_mean_leg_sway_and_duplicate_samples():
    hold = TurnHold(TurnHoldConfig(), (0, 0, 0), math.pi, 0.0, 1)
    for i in range(1, 181):
        t = i * 0.01
        pose = (0.04 * math.sin(2 * math.pi * t / 0.6), 0, 0)
        command, _ = hold.update(pose, t, 1, 0.35)
        count = len(hold.samples)
        again, _ = hold.update(pose, t, 1, 0.35)
        assert again == command and len(hold.samples) == count
    assert abs(hold.filtered[0]) < 0.002
    assert command == (0, 0)


@pytest.mark.parametrize(
    'stamp,context,pose,reason',
    [
        (1.1, 2, (0, 0, 0), 'context'),
        (0.9, 1, (0, 0, 0), 'backwards'),
        (1.1, 1, (0.26, 0, 0), 'drift'),
        (1.1, 1, (math.nan, 0, 0), 'Non-finite'),
        (22, 1, (0, 0, 0), 'timed out'),
    ],
)
def test_invalid_motion_or_epoch_stops_instead_of_reanchoring(stamp, context, pose, reason):
    hold = TurnHold(TurnHoldConfig(), (0, 0, 0), math.pi, 1.0, 1)
    with pytest.raises(ValueError, match=reason):
        hold.update(pose, stamp, context, 0.35)
    assert hold.anchor == (0, 0)


def test_pause_clears_velocity_history_without_forgiving_accumulated_drift():
    hold = TurnHold(TurnHoldConfig(), (0, 0, 0), math.pi, 1.0, 1)
    hold.update((0.1, 0, 0), 1.1, 1, 0.35)
    hold.discard_velocity_history()
    hold.update((0.12, 0, 0), 1.8, 1, 0.35)
    assert hold.anchor == (0, 0) and hold.velocity == (0, 0)
    assert hold.diagnostic['raw_drift_m'] == pytest.approx(0.12)


@pytest.mark.parametrize('gap', [0.31, 0.8, 2.0])
def test_sample_gap_continues_turn_with_original_anchor_and_bounded_feedback(gap):
    hold = TurnHold(TurnHoldConfig(), (0, 0, 0), math.pi, 1.0, 1)
    hold.update((0.02, 0, 0.1), 1.1, 1, 0.35)
    command, error = hold.update((0.12, 0, 0.2), 1.1 + gap, 1, 0.35)
    assert hold.phase == 'turn' and error > 0
    assert hold.anchor == (0, 0) and hold.heading == math.pi
    assert hold.diagnostic['raw_drift_m'] == pytest.approx(0.12)
    assert all(math.isfinite(value) for value in command)
    assert math.hypot(*command) <= hold.config.correction_limit + 1e-12
    assert command[0] < 0


def test_reference_crosses_pi_without_reversing_then_releases_without_stop():
    hold = TurnHold(TurnHoldConfig(), (0, 0, 3.0), -3.0, 1.0, 1)
    _, error = hold.update((0, 0, 3.0), 1.0, 1, 0.35)
    assert error > 0 and hold.phase == 'turn'
    hold.update((0, 0, -3.1), 1.1, 1, 0.35)
    assert hold.phase == 'release'
    for t in (1.3, 1.5, 1.7, 1.8):
        hold.update((0, 0, -3.0), t, 1, 0.35)
    assert hold.phase == 'done'


def test_small_initial_backward_sway_does_not_reverse_a_nearly_half_turn():
    hold = TurnHold(TurnHoldConfig(), (0, 0, 0), 3.0, 1.0, 1)
    _, error = hold.update((0, 0, -0.2), 1.1, 1, 0.35)
    assert error == pytest.approx(3.2)


@pytest.mark.parametrize(
    'key,value',
    [
        ('correction_limit', 0.5),
        ('position_gain', math.nan),
        ('exit_radius', 0.06),
        ('filter_seconds', 0),
        ('drift_limit', 0.6),
    ],
)
def test_bad_parameters_are_rejected(key, value):
    with pytest.raises(ValueError):
        TurnHoldConfig(**{key: value})


def turn_node(monkeypatch):
    monkeypatch.setattr('eldercare_delivery.navigation.executor.time.monotonic', lambda: 100)
    odometry = Odometry()
    odometry.header.stamp.sec = 10
    odometry.pose.pose.orientation.w = 1.0
    goal = NavigationGoal(mode=NavigationGoal.TRANSIT)
    goal.pose.pose.position.x = -1.0
    node = SimpleNamespace(
        path_original=goal,
        path_poses=[goal.pose],
        current_request_id=7,
        path_index=0,
        latest_odometry=odometry,
        latest_odometry_at=100,
        latest_odometry_stamp_at=100,
        latest_control_at=100,
        latest_control=dict(
            state='running', hardware_ready=True, root_tilt_deg=2, session_id='a', episode_id=1
        ),
        localization_epoch=('a', 2),
        departure_turn=None,
        departure_turn_used=False,
        departure_turn_config=TurnHoldConfig(),
        path_heading_tolerance=0.35,
        path_turn_max_angular=1,
        gait_minimums=(0.08, 0.06, 0.15),
        path_limits=(0.4, 0.5, 0.6),
        publish_command=Mock(),
        finish=Mock(),
    )
    return node


def test_executor_keeps_fast_turn_compensates_and_locks_reference(monkeypatch):
    node = turn_node(monkeypatch)
    assert ElderCareNavigationExecutor.update_departure_turn(node, (0, 0, 1), False) == (0, 0, 1)
    heading = node.departure_turn.heading
    for i in range(1, 8):
        node.latest_odometry.header.stamp.nanosec = i * 100000000
        node.latest_odometry.pose.pose.position.y = i * 0.02
        command = ElderCareNavigationExecutor.update_departure_turn(node, (0, 0, 1), False)
    assert command[1] < 0 and command[2] == 1
    assert node.departure_turn.heading == heading
    node.finish.assert_not_called()


@pytest.mark.parametrize('fault', ['tilt', 'epoch'])
def test_executor_fault_publishes_stop_and_fails_current_request(monkeypatch, fault):
    node = turn_node(monkeypatch)
    ElderCareNavigationExecutor.update_departure_turn(node, (0, 0, 1), False)
    if fault == 'tilt':
        node.latest_control['root_tilt_deg'] = 11
    else:
        node.localization_epoch = ('a', 3)
    assert ElderCareNavigationExecutor.update_departure_turn(node, (0, 0, 1), False) is None
    node.publish_command.assert_called_with((0, 0, 0))
    node.finish.assert_called_once()


@pytest.mark.parametrize(
    'mode,reverse', [(NavigationGoal.TARGET, False), (NavigationGoal.TRANSIT, True)]
)
def test_loaded_return_and_reverse_clearance_do_not_receive_turn_feedback(
    monkeypatch, mode, reverse
):
    node = turn_node(monkeypatch)
    node.path_original.mode = mode
    assert ElderCareNavigationExecutor.update_departure_turn(node, (0, 0, 0.6), reverse) == (
        0,
        0,
        0.6,
    )
    assert node.departure_turn is None
