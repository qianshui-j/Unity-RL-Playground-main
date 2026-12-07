import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry

from eldercare_delivery.msg import NavigationGoal, NavigationStatus
from eldercare_delivery.navigation import executor as MODULE
from eldercare_delivery.navigation.executor import (
    ElderCareNavigationExecutor,
    costmap_cell_cost,
    path_is_blocked_ahead,
    should_accept_replan,
)


class FakeFuture:
    def __init__(self, value=None, error=None):
        self._value = value
        self._error = error
        self._done = False
        self._callbacks = []

    def add_done_callback(self, callback):
        self._callbacks.append(callback)
        if self._done:
            callback(self)

    def resolve(self, value):
        self._value = value
        self._done = True
        for callback in list(self._callbacks):
            callback(self)

    def fail(self, error):
        self._error = error
        self._done = True
        for callback in list(self._callbacks):
            callback(self)

    def result(self):
        if self._error is not None:
            raise self._error
        return self._value


class FakeClock:
    def __init__(self, now=10.0):
        self.value = now
        self.paused = False

    def now(self):
        return self.value


def make_pose(x, y, yaw=0.0):
    msg = PoseStamped()
    msg.header.frame_id = 'map'
    msg.pose.position.x = float(x)
    msg.pose.position.y = float(y)
    msg.pose.orientation.z = math.sin(yaw * 0.5)
    msg.pose.orientation.w = math.cos(yaw * 0.5)
    return msg


def make_path(points):
    return [make_pose(x, y) for x, y in points]


def make_occupancy_grid(width=80, height=80, resolution=0.05, origin_x=-2.0, origin_y=-2.0):
    grid = OccupancyGrid()
    grid.info.width = width
    grid.info.height = height
    grid.info.resolution = resolution
    grid.info.origin.position.x = origin_x
    grid.info.origin.position.y = origin_y
    grid.info.origin.orientation.w = 1.0
    grid.data = [0] * (width * height)
    return grid


def paint_cell(grid, x, y, value):
    col = math.floor((x - grid.info.origin.position.x) / grid.info.resolution)
    row = math.floor((y - grid.info.origin.position.y) / grid.info.resolution)
    assert 0 <= col < grid.info.width and 0 <= row < grid.info.height
    grid.data[row * grid.info.width + col] = value


def make_wrapped_result(points, status=GoalStatus.STATUS_SUCCEEDED):
    return SimpleNamespace(
        status=status,
        result=SimpleNamespace(path=SimpleNamespace(poses=make_path(points))),
    )


def make_replan_node(
    points=((0.0, 0.0), (0.5, 0.0), (1.0, 0.0), (1.5, 0.0), (2.0, 0.0)),
    goal_xy=(2.0, 0.0),
    mode=NavigationGoal.TRANSIT,
    robot_xy=(0.0, 0.0),
    robot_yaw=0.0,
    now=10.0,
    costmap=None,
):
    odom = Odometry()
    odom.header.frame_id = 'map'
    odom.child_frame_id = 'base_link'
    odom.pose.pose = make_pose(*robot_xy, robot_yaw).pose

    goal = NavigationGoal()
    goal.request_id = 17
    goal.mode = mode
    goal.pose = make_pose(*goal_xy)

    sent_goals = []
    sent_futures = []
    action_client = SimpleNamespace(
        server_is_ready=lambda: True,
        send_goal_async=lambda g: (
            sent_goals.append(g),
            sent_futures.append(FakeFuture()),
            sent_futures[-1],
        )[-1],
    )

    clear_futures = []
    clear_client = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda req: (clear_futures.append(FakeFuture()), clear_futures[-1])[-1],
    )

    commands = []
    finished = []
    clock = FakeClock(now)
    initial_handle = Mock(name='initial_handle')
    node = SimpleNamespace(
        execution_clock=clock,
        goal_frame='map',
        docking_lead_distance=0.0,
        current_request_id=17,
        current_handle=initial_handle,
        cancel_requested=set(),
        finalized=set(),
        latest_odometry=odom,
        latest_odometry_at=100.0,
        latest_control={'state': 'running', 'hardware_ready': True},
        latest_control_at=100.0,
        require_physical_stop=False,
        path_poses=make_path(points),
        path_index=0,
        path_started_at=5.0,
        path_timeout=120.0,
        path_original=goal,
        path_lookahead=0.35,
        path_limits=(0.4, 0.5, 1.0),
        path_waypoint_tolerance=0.05,
        path_heading_tolerance=0.35,
        path_docking_distance=0.30,
        path_turn_max_angular=1.0,
        path_tracking_yaw_gain=2.0,
        path_reverse_start=None,
        gait_minimums=(0.08, 0.06, 0.15),
        docking_limits=(0.4, 0.3, 0.6),
        docking_tolerances=(0.12, 0.15),
        departure_turn_enabled=False,
        departure_turn=None,
        departure_turn_used=True,
        departure_turn_diagnostic=None,
        transit_continuous_arrival=False,
        target_continuous_arrival=False,
        transit_arrival_active=False,
        parking_region=None,
        last_motion_command=(0.0, 0.0, 0.0),
        action_client=action_client,
        costmap_clear_client=clear_client,
        latest_global_costmap=costmap,
        latest_global_costmap_at=100.0,
        path_replan_enabled=True,
        path_replan_interval_sec=1.5,
        path_replan_min_remaining_distance=0.75,
        path_replan_obstacle_lookahead=1.8,
        path_replan_lethal_cost=253,
        path_replan_improvement_margin=0.15,
        path_replan_max_consecutive_failures=3,
        replan_in_flight=False,
        replan_request_id=0,
        replan_token=0,
        replan_handle=None,
        replan_triggered_by_block=False,
        replan_started_at=0.0,
        last_replan_at=9.5,
        next_replan_retry_at=0.0,
        consecutive_replan_failures=0,
        replan_clear_attempted=False,
        replan_clear_future=None,
        replan_diagnostic=None,
        diagnostic_publisher=None,
        publish_command=commands.append,
        finish=lambda rid, state, detail: (
            finished.append((rid, state, detail)),
            setattr(node, 'current_request_id', 0),
            setattr(node, 'path_poses', []),
        ),
    )
    return node, commands, finished, sent_goals, sent_futures, clear_futures, initial_handle


def test_costmap_cell_cost_maps_occupancy_grid_and_raw_costmap():
    grid = make_occupancy_grid()
    paint_cell(grid, 0.02, 0.02, 0)
    paint_cell(grid, 0.12, 0.02, 50)
    paint_cell(grid, 0.22, 0.02, 99)
    paint_cell(grid, 0.32, 0.02, 100)
    paint_cell(grid, 0.42, 0.02, -1)

    assert costmap_cell_cost(grid, 0.02, 0.02) == 0
    assert 120 <= costmap_cell_cost(grid, 0.12, 0.02) <= 135
    assert costmap_cell_cost(grid, 0.22, 0.02) == 253
    assert costmap_cell_cost(grid, 0.32, 0.02) == 254
    assert costmap_cell_cost(grid, 0.42, 0.02) is None
    assert costmap_cell_cost(grid, 10.0, 0.0) is None

    raw_costmap = SimpleNamespace(
        metadata=SimpleNamespace(
            size_x=4,
            size_y=4,
            resolution=0.5,
            origin=make_pose(0.0, 0.0).pose,
        ),
        data=[0, 253, 254, 255] + [0] * 12,
    )
    assert costmap_cell_cost(raw_costmap, 0.2, 0.2) == 0
    assert costmap_cell_cost(raw_costmap, 0.7, 0.2) == 253
    assert costmap_cell_cost(raw_costmap, 1.2, 0.2) == 254
    assert costmap_cell_cost(raw_costmap, 1.7, 0.2) is None


def test_path_is_blocked_ahead_detects_inscribed_and_subdivides_sparse_segments():
    grid = make_occupancy_grid(width=100, height=40, origin_x=-0.5, origin_y=-1.0)
    # Single inscribed (99 -> 253) cell sitting in the middle of a sparse 2 m segment.
    paint_cell(grid, 0.82, 0.02, 99)
    sparse_path = make_path([(0.0, 0.0), (2.0, 0.0)])

    blocked, dist = path_is_blocked_ahead(grid, sparse_path, 0, lookahead_m=1.5, lethal_cost=253)
    assert blocked is True
    assert dist == pytest.approx(0.80, abs=0.05)

    # Same obstacle outside shorter lookahead is ignored.
    blocked_short, dist_short = path_is_blocked_ahead(
        grid, sparse_path, 0, lookahead_m=0.6, lethal_cost=253
    )
    assert blocked_short is False and dist_short is None

    # Table-edge jitter inside goal_ignore_radius_m is skipped.
    table_goal = make_pose(0.95, 0.0).pose
    blocked_goal, _ = path_is_blocked_ahead(
        grid,
        sparse_path,
        0,
        lookahead_m=1.5,
        lethal_cost=253,
        goal_pose=table_goal,
        goal_ignore_radius_m=0.30,
    )
    assert blocked_goal is False


def test_should_accept_replan_enforces_hysteresis_and_allows_safer_or_blocked_detour():
    grid = make_occupancy_grid(width=100, height=80, origin_x=-0.5, origin_y=-2.0)
    current_pose = make_pose(0.0, 0.0).pose
    old_path = make_path([(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)])
    # Symmetric slight bend (nearly identical length -> rejected to avoid oscillation).
    jitter_path = make_path([(0.0, 0.0), (1.0, 0.15), (2.0, 0.0)])
    accept, reason = should_accept_replan(
        False, old_path, 0, jitter_path, current_pose, grid, 1.8, 0.15, 253
    )
    assert accept is False and reason == 'hysteresis_kept_current'

    # Significantly shorter path (> 0.15 m shorter) is accepted.
    long_old = make_path([(0.0, 0.0), (1.0, 0.9), (2.0, 0.0)])
    accept_short, reason_short = should_accept_replan(
        False, long_old, 0, old_path, current_pose, grid, 1.8, 0.15, 253
    )
    assert accept_short is True and reason_short == 'shorter_path'

    # Grazing high-inflation cost (~215) while detour drops cost to 0 -> accepted smoothly.
    paint_cell(grid, 1.0, 0.0, 85)
    detour = make_path([(0.0, 0.0), (1.0, 0.45), (2.0, 0.0)])
    accept_safe, reason_safe = should_accept_replan(
        False, old_path, 0, detour, current_pose, grid, 1.8, 0.15, 253
    )
    assert accept_safe is True and reason_safe == 'lower_obstacle_cost'

    # Blocked path accepts even a much longer clear detour, but rejects a blocked candidate.
    paint_cell(grid, 1.0, 0.0, 100)
    wide_detour = make_path([(0.0, 0.0), (0.0, 1.2), (2.0, 1.2), (2.0, 0.0)])
    accept_blk, reason_blk = should_accept_replan(
        True, old_path, 0, wide_detour, current_pose, grid, 1.8, 0.15, 253
    )
    assert accept_blk is True and reason_blk == 'blocked_detour'

    reject_blk, reason_rej = should_accept_replan(
        True, old_path, 0, old_path, current_pose, grid, 1.8, 0.15, 253
    )
    assert reject_blk is False and reason_rej == 'candidate_also_blocked'


def test_emergency_replan_stops_immediately_and_swaps_path_preserving_timeout(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    grid = make_occupancy_grid(width=100, height=80, origin_x=-0.5, origin_y=-2.0)
    paint_cell(grid, 0.62, 0.02, 100)

    node, commands, finished, sent_goals, sent_futures, _, initial_handle = make_replan_node(
        costmap=grid, now=10.0
    )
    node.last_replan_at = 9.9  # Within periodic interval; only emergency trigger fires.
    ElderCareNavigationExecutor.update_path_following(node)

    assert commands == [(0.0, 0.0, 0.0)]
    assert len(sent_goals) == 1
    assert sent_goals[0].use_start is True
    assert sent_goals[0].start.pose.position.x == pytest.approx(0.0)
    assert node.replan_in_flight is True
    assert node.current_handle is initial_handle

    # Resolve async response and detour result.
    result_future = FakeFuture()
    replan_handle = SimpleNamespace(
        accepted=True,
        get_result_async=lambda: result_future,
        cancel_goal_async=Mock(),
    )
    sent_futures[0].resolve(replan_handle)
    detour_points = [(-0.2, 0.0), (0.02, 0.0), (0.6, 0.8), (1.4, 0.8), (2.0, 0.0)]
    result_future.resolve(make_wrapped_result(detour_points))

    assert not finished
    assert node.replan_in_flight is False
    assert len(node.path_poses) == len(detour_points)
    assert node.path_index == 1  # Closest waypoint to (0, 0), skipping (-0.2, 0).
    assert node.path_started_at == 5.0  # Original timeout reference preserved.
    assert node.departure_turn_used is True
    assert node.replan_diagnostic['phase'] == 'switched'
    assert node.replan_diagnostic['reason'] == 'blocked_detour'


def test_periodic_replan_runs_without_stopping_and_applies_hysteresis(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    grid = make_occupancy_grid(width=100, height=80, origin_x=-0.5, origin_y=-2.0)
    initial_points = [(0.0, 0.0), (1.0, 0.8), (2.0, 0.0)]
    node, commands, finished, sent_goals, sent_futures, _, _ = make_replan_node(
        points=initial_points, costmap=grid, now=12.0, robot_yaw=math.atan2(0.8, 1.0)
    )
    node.last_replan_at = 10.0  # Elapsed 2.0 s >= 1.5 s interval.
    original_path_ref = node.path_poses

    ElderCareNavigationExecutor.update_path_following(node)
    assert len(sent_goals) == 1
    assert len(commands) == 1 and any(abs(v) > 0.0 for v in commands[0])

    # Equal-length alternative rejected by hysteresis.
    rf1 = FakeFuture()
    sent_futures[0].resolve(SimpleNamespace(accepted=True, get_result_async=lambda: rf1))
    rf1.resolve(make_wrapped_result([(0.0, 0.0), (1.0, -0.8), (2.0, 0.0)]))
    assert node.path_poses is original_path_ref
    assert node.replan_diagnostic['phase'] == 'kept_current'

    # Next period returns a genuinely shorter straight path -> switched without stopping.
    node.execution_clock.value = 14.0
    ElderCareNavigationExecutor.update_path_following(node)
    assert len(sent_goals) == 2
    assert any(abs(v) > 0.0 for v in commands[-1])
    rf2 = FakeFuture()
    sent_futures[1].resolve(SimpleNamespace(accepted=True, get_result_async=lambda: rf2))
    rf2.resolve(make_wrapped_result([(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)]))
    assert node.path_poses is not original_path_ref
    assert node.replan_diagnostic['phase'] == 'switched'
    assert node.replan_diagnostic['reason'] == 'shorter_path'
    assert not finished


@pytest.mark.parametrize(
    'gate_name',
    [
        'disabled',
        'transit_arrival_active',
        'departure_turn',
        'parking_region',
        'too_close_to_goal',
        'direct_mode',
        'retreat_mode',
        'grasp_adjust_mode',
        'face_table_mode',
    ],
)
def test_replan_safety_gates_block_replanning_in_protected_phases(monkeypatch, gate_name):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    grid = make_occupancy_grid(width=100, height=80, origin_x=-0.5, origin_y=-2.0)
    paint_cell(grid, 0.62, 0.02, 100)
    node, _, _, sent_goals, _, _, _ = make_replan_node(costmap=grid, now=20.0)
    node.last_replan_at = 0.0

    if gate_name == 'disabled':
        node.path_replan_enabled = False
    elif gate_name == 'transit_arrival_active':
        node.transit_arrival_active = True
    elif gate_name == 'departure_turn':
        node.departure_turn = SimpleNamespace(heading=0.0)
    elif gate_name == 'parking_region':
        node.parking_region = {'id': 'park-1'}
    elif gate_name == 'too_close_to_goal':
        node.path_original.pose = make_pose(0.60, 0.0)
    elif gate_name == 'direct_mode':
        node.path_original.mode = NavigationGoal.DIRECT
    elif gate_name == 'retreat_mode':
        node.path_original.mode = NavigationGoal.RETREAT
    elif gate_name == 'grasp_adjust_mode':
        node.path_original.mode = NavigationGoal.GRASP_ADJUST
    elif gate_name == 'face_table_mode':
        node.path_original.mode = NavigationGoal.FACE_TABLE

    stopped = ElderCareNavigationExecutor.update_path_replan(node, 20.0, node.path_original)
    assert stopped is False
    assert sent_goals == []


@pytest.mark.parametrize('invalidation', ['departure_turn', 'transit_arrival', 'superseded'])
def test_stale_replan_callback_is_discarded_without_mutating_path(monkeypatch, invalidation):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    grid = make_occupancy_grid(width=100, height=80, origin_x=-0.5, origin_y=-2.0)
    paint_cell(grid, 0.62, 0.02, 100)
    node, _, _, sent_goals, sent_futures, _, _ = make_replan_node(costmap=grid, now=10.0)
    original_ref = node.path_poses

    ElderCareNavigationExecutor.update_path_following(node)
    assert len(sent_goals) == 1
    result_future = FakeFuture()
    cancel_mock = Mock()
    handle = SimpleNamespace(
        accepted=True,
        get_result_async=lambda: result_future,
        cancel_goal_async=cancel_mock,
    )

    if invalidation == 'superseded':
        node.current_request_id = 99
        sent_futures[0].resolve(handle)
        cancel_mock.assert_called_once()
        assert node.path_poses is original_ref
        return

    sent_futures[0].resolve(handle)
    if invalidation == 'departure_turn':
        node.departure_turn = SimpleNamespace(heading=1.5)
    elif invalidation == 'transit_arrival':
        node.transit_arrival_active = True
    result_future.resolve(make_wrapped_result([(0.0, 0.0), (0.6, 0.8), (2.0, 0.0)]))
    assert node.path_poses is original_ref
    assert node.replan_in_flight is False


def test_blocked_path_prevents_premature_continuous_arrival_entry(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    grid = make_occupancy_grid(width=100, height=80, origin_x=-0.5, origin_y=-2.0)
    paint_cell(grid, 0.50, 0.0, 100)
    node, commands, _, sent_goals, _, _, _ = make_replan_node(
        points=[(0.0, 0.0), (0.5, 0.0), (1.05, 0.0)],
        goal_xy=(1.05, 0.0),
        costmap=grid,
        now=10.0,
    )
    node.transit_continuous_arrival = True
    node.require_physical_stop = True

    arrival_calls = []
    monkeypatch.setattr(
        ElderCareNavigationExecutor,
        'update_transit_arrival',
        lambda self, now, orig: arrival_calls.append(now),
    )

    ElderCareNavigationExecutor.update_path_following(node)
    assert arrival_calls == []
    assert commands == [(0.0, 0.0, 0.0)]
    assert len(sent_goals) == 1

    # Once already inside continuous arrival, replanning must never interrupt it.
    node.transit_arrival_active = True
    ElderCareNavigationExecutor.update_path_following(node)
    assert arrival_calls == [10.0]


def test_replan_failure_ignores_periodic_and_clears_then_fails_when_blocked(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    grid = make_occupancy_grid(width=100, height=80, origin_x=-0.5, origin_y=-2.0)
    node, commands, finished, _, sent_futures, clear_futures, _ = make_replan_node(
        costmap=grid, now=12.0
    )
    node.last_replan_at = 10.0

    # Periodic replan failure while clear -> silently ignored.
    ElderCareNavigationExecutor.update_path_following(node)
    rf = FakeFuture()
    sent_futures[0].resolve(SimpleNamespace(accepted=True, get_result_async=lambda: rf))
    rf.resolve(make_wrapped_result([], status=GoalStatus.STATUS_ABORTED))
    assert not finished
    assert node.consecutive_replan_failures == 0
    assert node.replan_diagnostic['phase'] == 'ignored_failure'

    # Now block the path ahead and abort 3 consecutive replans.
    paint_cell(grid, 0.62, 0.02, 100)
    node.execution_clock.value = 13.0
    ElderCareNavigationExecutor.update_path_following(node)
    rf1 = FakeFuture()
    sent_futures[1].resolve(SimpleNamespace(accepted=True, get_result_async=lambda: rf1))
    rf1.resolve(make_wrapped_result([], status=GoalStatus.STATUS_ABORTED))
    assert node.consecutive_replan_failures == 1
    assert len(clear_futures) == 1  # ClearEntireCostmap invoked once.
    assert not finished

    # Complete clear, wait backoff, fail #2 (must not clear costmap a second time).
    clear_futures[0].resolve(SimpleNamespace())
    node.execution_clock.value = 13.6
    ElderCareNavigationExecutor.update_path_following(node)
    assert len(sent_futures) == 3
    sent_futures[2].resolve(SimpleNamespace(accepted=False))
    assert node.consecutive_replan_failures == 2
    assert len(clear_futures) == 1
    assert not finished

    # Fail #3 reaches limit -> fails cleanly with diagnostic recorded.
    node.execution_clock.value = 14.1
    ElderCareNavigationExecutor.update_path_following(node)
    assert len(sent_futures) == 4
    rf3 = FakeFuture()
    sent_futures[3].resolve(SimpleNamespace(accepted=True, get_result_async=lambda: rf3))
    rf3.resolve(make_wrapped_result([], status=GoalStatus.STATUS_ABORTED))
    assert len(finished) == 1
    assert finished[0][1] == NavigationStatus.FAILED
    assert '3 consecutive times' in finished[0][2]
    assert commands[-1] == (0.0, 0.0, 0.0)
