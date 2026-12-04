from types import SimpleNamespace as NS

import pytest

from x2_grasp.grasp_navigation import (
    check_localization, navigation_status, run_sequence, stored_destination,
)


class Robot:
    def __init__(self, fail=None):
        self.events = []
        self.fail = fail

    def record(self, event):
        self.events.append(event)
        if event == self.fail:
            raise RuntimeError(event)

    def prepare(self):
        self.record("prepare")
        return "destination"

    def switch_mode(self, mode):
        self.record(mode)

    def read_joints(self):
        self.record("read_joints")
        return "initial"

    def grasp(self):
        self.record("grasp")

    def wait_for_return(self, initial):
        assert initial == "initial"
        self.record("return")

    def check_ready(self, destination):
        assert destination == "destination"
        self.record("ready")

    def navigate(self, destination):
        assert destination == "destination"
        self.record("navigate")

    def retreat(self, destination):
        assert destination == "destination"
        self.record("retreat")

    def log(self, message):
        self.record("preview_complete")


def test_preview_never_changes_modes_or_navigates():
    robot = Robot()
    run_sequence(robot, execute=False)
    assert robot.events == ["prepare", "grasp", "preview_complete"]


def test_navigation_requires_grasp_measured_return_and_mode_handoff():
    robot = Robot()
    run_sequence(robot, execute=True)
    assert robot.events == ["prepare", "STAND_DEFAULT", "UPPERBODY_REMOTE_SPLIT",
                            "read_joints", "grasp", "return", "STAND_DEFAULT", "ready",
                            "retreat", "ready", "navigate"]


@pytest.mark.parametrize("failure", ["prepare", "STAND_DEFAULT", "UPPERBODY_REMOTE_SPLIT",
                                     "read_joints", "grasp", "return", "ready", "retreat"])
def test_any_failed_gate_blocks_navigation(failure):
    robot = Robot(fail=failure)
    with pytest.raises(RuntimeError):
        run_sequence(robot, execute=True)
    assert "navigate" not in robot.events


def test_failed_post_grasp_handoff_blocks_navigation():
    robot = Robot()
    original = robot.switch_mode
    def switch(mode):
        if "grasp" in robot.events:
            raise RuntimeError("handoff rejected")
        original(mode)
    robot.switch_mode = switch
    with pytest.raises(RuntimeError, match="handoff rejected"):
        run_sequence(robot, execute=True)
    assert "navigate" not in robot.events


def response(**overrides):
    return NS(**dict(dict(task_type=2, task_id=123, map_id=456, task_status=1), **overrides))


@pytest.mark.parametrize("override", [{"task_id": 1}, {"map_id": 1}, {"task_type": 1}])
def test_latched_or_foreign_completion_is_ignored(override):
    assert navigation_status(response(task_status=4, **override), 123, 456) is None


@pytest.mark.parametrize("status", [2, 3, 10, 11, 12, 13, 22, 31, 255])
def test_failure_pause_and_unknown_status_are_not_success(status):
    with pytest.raises(RuntimeError):
        navigation_status(response(task_status=status), 123, 456)


def test_only_finished_completes_navigation():
    for status in (0, 1):
        assert navigation_status(response(task_status=status), 123, 456) is False
    assert navigation_status(response(task_status=4), 123, 456) is True


@pytest.mark.parametrize("slam,map_id,main", [(0, 456, 0), (1, 456, 0), (3, 987, 0), (3, 456, 3)])
def test_wrong_map_missing_localization_and_existing_task_are_rejected(slam, map_id, main):
    with pytest.raises(RuntimeError):
        check_localization(NS(slam_state=slam, loc_map_id=map_id, main_state=main), 456, idle=True)


def test_idle_and_active_navigation_localization():
    state = NS(slam_state=3, loc_map_id=456, main_state=0)
    check_localization(state, 456, idle=True)
    state.main_state = 5
    check_localization(state, 456, idle=False)
    with pytest.raises(RuntimeError):
        check_localization(state, 456, idle=True)


def map_reply():
    return NS(code=0, map_id=456, navi_points=[NS(point_id=12, navi_point=NS(x=1.0, y=2.0, theta=0.5))])


def test_saved_point_uses_official_pose_and_map_id():
    point = stored_destination(map_reply(), 12)
    assert (point.map_id, point.point_id, point.x, point.y, point.yaw) == (456, 12, 1.0, 2.0, 0.5)


@pytest.mark.parametrize("bad", ["missing", "duplicate", "nan", "service_error", "map_zero"])
def test_invalid_saved_point_is_rejected(bad):
    reply = map_reply()
    if bad == "missing": reply.navi_points = []
    if bad == "duplicate": reply.navi_points *= 2
    if bad == "nan": reply.navi_points[0].navi_point.x = float("nan")
    if bad == "service_error": reply.code = 1
    if bad == "map_zero": reply.map_id = 0
    with pytest.raises((ValueError, RuntimeError)):
        stored_destination(reply, 12)
