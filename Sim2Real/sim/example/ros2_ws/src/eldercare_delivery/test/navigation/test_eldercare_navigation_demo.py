import math
from pathlib import Path
from types import SimpleNamespace

import pytest
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from eldercare_delivery.msg import NavigationGoal, NavigationStatus
from nav_msgs.msg import OccupancyGrid


from eldercare_delivery.navigation import demo as MODULE

SCRIPT = Path(MODULE.__file__)


def test_map_docking_avoids_shelf_even_when_radial_approach_is_occupied():
    grid = OccupancyGrid()
    grid.info.resolution = 0.05
    grid.info.width = grid.info.height = 80
    grid.info.origin.position.x = grid.info.origin.position.y = -2.0
    # Shelf occupies the left half of the map; target is at its edge.
    grid.data = [100 if column < 40 else 0 for _row in range(80) for column in range(80)]
    target = PoseStamped()
    target.pose.position.x = -0.05
    robot = Pose()
    robot.position.x, robot.position.y = -0.05, 1.5
    radial = MODULE.select_docking_pose(target, robot, 0.55)
    assert not MODULE.footprint_is_free(grid, radial.pose.position.x, radial.pose.position.y, 0.30)
    docking = MODULE.select_map_docking_pose(target, robot, 0.55, grid, 0.30)
    assert MODULE.footprint_is_free(grid, docking.pose.position.x, docking.pose.position.y, 0.30)
    assert docking.pose.position.x > 0.30
    assert math.hypot(
        docking.pose.position.x - target.pose.position.x,
        docking.pose.position.y - target.pose.position.y,
    ) == pytest.approx(0.55)


def test_map_docking_rejects_target_without_base_clearance():
    grid = OccupancyGrid()
    grid.info.resolution = 0.1
    grid.info.width = grid.info.height = 20
    grid.data = [100] * 400
    robot = Pose()
    robot.position.y = 1.0
    with pytest.raises(ValueError, match='No footprint-clear'):
        MODULE.select_map_docking_pose(PoseStamped(), robot, 0.55, grid, 0.30)


def test_box_face_approach_keeps_jaw_alignment_instead_of_shortest_diagonal():
    grid = OccupancyGrid()
    grid.info.resolution = 0.05
    grid.info.width = grid.info.height = 80
    grid.info.origin.position.x = grid.info.origin.position.y = -2.0
    grid.data = [0] * 6400
    robot = Pose()
    robot.position.y = 1.5
    goal = MODULE.select_map_docking_pose(PoseStamped(), robot, 0.55, grid, 0.30, -0.18, 0.0)
    assert goal.pose.position.x == pytest.approx(0.55)
    assert goal.pose.position.y == pytest.approx(0.0)
    assert MODULE.footprint_is_free(grid, goal.pose.position.x, goal.pose.position.y, 0.30)


def test_docking_can_use_measured_box_jaw_yaw_after_map_clearance_selection():
    grid = OccupancyGrid()
    grid.info.resolution = 0.05
    grid.info.width = grid.info.height = 80
    grid.info.origin.position.x = grid.info.origin.position.y = -2.0
    grid.data = [0] * 6400
    robot = Pose()
    robot.position.y = 1.5
    goal = MODULE.select_map_docking_pose(PoseStamped(), robot, 0.55, grid, 0.30, 0.0, 0.0, math.pi)
    assert goal.pose.orientation.z == pytest.approx(1.0)
    assert abs(goal.pose.orientation.w) < 1e-12
    with pytest.raises(ValueError, match='docking_yaw'):
        MODULE.select_map_docking_pose(PoseStamped(), robot, 0.55, grid, 0.30, 0.0, 0.0, math.nan)


def test_target_metadata_maps_indices_to_normalized_profiles():
    result = MODULE.parse_target_types(
        '{"targets":[{"index":0,"type":"Cup"},{"index":1,"type":"Medicine_Bottle"}]}'
    )
    assert result == {0: 'cup', 1: 'medicinebottle'}


@pytest.mark.parametrize(
    'payload',
    [
        'not json',
        '{}',
        '{"targets":[{"index":0,"type":"Cup"},{"index":0,"type":"Milk"}]}',
    ],
)
def test_target_metadata_rejects_invalid_contract(payload):
    with pytest.raises(ValueError):
        MODULE.parse_target_types(payload)


def test_docking_pose_stays_off_target_and_faces_it():
    target = PoseStamped()
    target.header.frame_id = 'map'
    target.pose.position.x = 3.0
    target.pose.position.y = 4.0
    robot = SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0))

    result = MODULE.select_docking_pose(target, robot, 1.0)

    assert result.header.frame_id == 'map'
    assert result.pose.position.x == pytest.approx(2.4)
    assert result.pose.position.y == pytest.approx(3.2)
    assert math.hypot(
        target.pose.position.x - result.pose.position.x,
        target.pose.position.y - result.pose.position.y,
    ) == pytest.approx(1.0)
    yaw = 2.0 * math.atan2(result.pose.orientation.z, result.pose.orientation.w)
    assert yaw == pytest.approx(math.atan2(4.0, 3.0))


def test_docking_pose_places_target_at_requested_arm_lateral_offset():
    target = PoseStamped()
    target.pose.position.x = 1.0
    robot = SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0))

    result = MODULE.select_docking_pose(target, robot, 0.50, -0.06)

    yaw = 2.0 * math.atan2(result.pose.orientation.z, result.pose.orientation.w)
    dx = target.pose.position.x - result.pose.position.x
    dy = target.pose.position.y - result.pose.position.y
    local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
    assert local_y == pytest.approx(-0.06)


@pytest.mark.parametrize('offset', [0.5, -0.5, math.inf, math.nan])
def test_docking_pose_rejects_invalid_lateral_offset(offset):
    target = PoseStamped()
    target.pose.position.x = 1.0
    robot = SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0))
    with pytest.raises(ValueError, match='target_lateral_offset'):
        MODULE.select_docking_pose(target, robot, 0.5, offset)


def test_docking_pose_does_not_mutate_target_fact():
    target = PoseStamped()
    target.header.frame_id = 'map'
    target.pose.position.x = 1.0
    target.pose.orientation.w = 1.0
    robot = SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0))

    result = MODULE.select_docking_pose(target, robot, 0.4)

    assert result is not target
    assert target.pose.position.x == 1.0
    assert target.pose.orientation.w == 1.0


@pytest.mark.parametrize('stand_off', [0.0, -0.1, math.nan])
def test_docking_pose_rejects_invalid_stand_off(stand_off):
    target = PoseStamped()
    target.pose.position.x = 1.0
    robot = SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0))
    with pytest.raises(ValueError, match='stand_off'):
        MODULE.select_docking_pose(target, robot, stand_off)


def test_docking_pose_rejects_coincident_robot_and_target():
    target = PoseStamped()
    robot = SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0))
    with pytest.raises(ValueError, match='coincident'):
        MODULE.select_docking_pose(target, robot, 0.5)


def test_home_pose_has_requested_planar_transform():
    result = MODULE.home_pose('map', 1.25, -0.5, math.pi / 2)
    assert result.header.frame_id == 'map'
    assert result.pose.position.x == pytest.approx(1.25)
    assert result.pose.position.y == pytest.approx(-0.5)
    assert result.pose.orientation.z == pytest.approx(math.sqrt(0.5))
    assert result.pose.orientation.w == pytest.approx(math.sqrt(0.5))


def test_pose_array_selection_preserves_header_and_does_not_alias():
    facts = PoseArray()
    facts.header.frame_id = 'map'
    first = Pose()
    second = Pose()
    second.position.x = 2.5
    facts.poses = [first, second]

    result = MODULE.pose_from_array(facts, 1)

    assert result.header.frame_id == 'map'
    assert result.pose.position.x == pytest.approx(2.5)
    result.pose.position.x = 8.0
    assert facts.poses[1].position.x == pytest.approx(2.5)


def test_pose_array_selection_rejects_missing_index():
    with pytest.raises(ValueError, match='outside 0 poses'):
        MODULE.pose_from_array(PoseArray(), 3)


def test_demo_target_selection_is_independent_of_unity_operator_controls():
    source = SCRIPT.read_text(encoding='utf-8')
    assert "'target_index_topic', '/eldercare/navigation_demo/target_index'" in source
    assert "'competition_status_topic', '/eldercare/competition/status'" in source
    assert 'if not self.competition_running:' in source
    assert 'self.send_goal(self.home, NavigationGoal.TARGET)' in source
    assert "'medicinebox': 0.55" in source
    assert "'medicinebox': 0.0" in source
    assert "'medicinebox': 6.4" in source


def test_grasp_adjustment_is_forwarded_with_its_own_navigation_mode():
    sent = []
    node = SimpleNamespace(
        goal_frame='map',
        send_goal=lambda pose, mode: sent.append((pose, mode)),
        publish_local_failure=lambda detail: pytest.fail(detail),
    )
    goal = PoseStamped()
    goal.header.frame_id = 'map'
    MODULE.ElderCareNavigationDemo.receive_grasp_adjust_goal(node, goal)
    assert sent == [(goal, NavigationGoal.GRASP_ADJUST)]


def test_navigation_request_acknowledges_forwarding_before_executor_result():
    goals, statuses = [], []
    session = MODULE.NavigationSession(10.0)
    node = SimpleNamespace(
        session=session,
        execution_clock=SimpleNamespace(now=lambda: 20.0),
        goal_publisher=SimpleNamespace(publish=goals.append),
        status_publisher=SimpleNamespace(publish=statuses.append),
    )
    goal = PoseStamped()
    goal.header.frame_id = 'map'
    MODULE.ElderCareNavigationDemo.send_goal(node, goal, NavigationGoal.GRASP_ADJUST)
    assert len(goals) == len(statuses) == 1
    assert statuses[0].request_id == goals[0].request_id
    assert statuses[0].state == NavigationStatus.ACCEPTED


def test_navigation_session_supersedes_and_ignores_stale_completion():
    session = MODULE.NavigationSession(10.0)
    previous, first = session.begin(20.0)
    assert previous == 0
    assert first == 1

    previous, second = session.begin(21.0)
    assert previous == first
    assert second == 2
    assert session.complete(first) is False
    assert session.active_request_id == second
    assert session.complete(second) is True
    assert session.active_request_id == 0


def test_navigation_session_timeout_is_bounded_and_cleared():
    session = MODULE.NavigationSession(5.0)
    _, request_id = session.begin(10.0)
    assert session.overdue(15.0) is False
    assert session.overdue(15.01) is True
    assert session.complete(request_id) is True
    assert session.overdue(100.0) is False


@pytest.mark.parametrize('timeout', [0.0, -1.0, math.inf, math.nan])
def test_navigation_session_rejects_invalid_timeout(timeout):
    with pytest.raises(ValueError, match='timeout'):
        MODULE.NavigationSession(timeout)
