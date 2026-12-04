from types import SimpleNamespace

import pytest

from x2_arm.config import ArmSide
from x2_grasp.grasp_errors import GraspCancelled
from x2_grasp.grasp_executor import execute_grasp


@pytest.mark.parametrize("retracted", [False, True])
@pytest.mark.parametrize("stop", [None, "cancel", "failure"])
@pytest.mark.parametrize("lowering", [False, True])
def test_holding_return_finishes_before_completion(retracted, stop, lowering):
    initial = [0.0] * 14
    clearance = [0.1] * 14
    result = lambda value: SimpleNamespace(arm_pos=[value] * 14)
    plan = SimpleNamespace(
        side=ArmSide.RIGHT, retract_arm_pos=clearance,
        pre_grasp=result(0.2), approach_steps=[result(0.3)],
        grasp=result(0.3), lift_steps=[result(0.4)],
        post_grasp=result(0.4), achieved_lift=0.04,
        high_retract_steps=[result(0.5)] if retracted else [],
        place_steps=[],
        return_segments=[("returning_high", [result(0.15 if lowering else 0.1)]),
                         *([("return_lowering", [result(0.1)])] if lowering else []),
                         ("returning", [result(0.0)])],
    )
    args = SimpleNamespace(
        duration=4.0, approach_duration=3.0, initial_close_seconds=2.0,
        open_seconds=0.5, grip_close_seconds=2.0, lift_step=0.02,
        cup_grip_close_position=0.1,
    )
    events = []
    canceled = False

    def feedback(stage, detail):
        nonlocal canceled
        events.append((stage, detail))
        if stage.startswith("return") and stop == "cancel":
            canceled = True

    def trajectory(start, goal, duration, **kwargs):
        if stop == "failure" and events[-1][0].startswith("return"):
            raise RuntimeError("return failed")
        events.append(("move", list(start), list(goal)))

    node = SimpleNamespace(
        publish_trajectory=trajectory,
        close_gripper=lambda *a, **kw: events.append(("close",)),
        open_gripper=lambda *a, **kw: events.append(("open",)),
        set_gripper_position=lambda *a, **kw: events.append(("grip",)),
        solver=SimpleNamespace(clip_arm_pos=lambda joints: list(joints)),
    )
    if stop:
        with pytest.raises(GraspCancelled if stop == "cancel" else RuntimeError):
            execute_grasp(node, initial, plan, args, "cup", lambda: canceled, feedback)
        assert not any(event[0] == "completed" for event in events)
    else:
        execute_grasp(node, initial, plan, args, "cup", lambda: canceled, feedback)
        moves = [event for event in events if event[0] == "move"]
        expected = [
            ("move", [0.5 if retracted else 0.4] * 14, [0.15 if lowering else 0.1] * 14),
            *([("move", [0.15] * 14, clearance)] if lowering else []),
            ("move", clearance, initial),
        ]
        assert moves[-len(expected):] == expected
        assert sum(event[2] == initial for event in moves) == 1
        assert events[-1][0] == "completed"
    grip_index = next(i for i, event in enumerate(events) if event[0] == "grip")
    assert not any(event[0] in {"open", "close", "grip"} for event in events[grip_index + 1:])


@pytest.mark.parametrize("segments", [
    [], [("returning", [])],
    [("returning", [SimpleNamespace(arm_pos=[0.1] * 14)])],
])
def test_incomplete_return_plan_is_rejected_before_any_commands(segments):
    with pytest.raises(RuntimeError, match="initial joint posture"):
        execute_grasp(
            SimpleNamespace(solver=SimpleNamespace(clip_arm_pos=lambda joints: list(joints))),
            [0.0] * 14,
            SimpleNamespace(return_segments=segments), SimpleNamespace(), "cup",
        )


def test_initial_cancel_takes_precedence_over_plan_validation():
    with pytest.raises(GraspCancelled):
        execute_grasp(
            SimpleNamespace(), [0.0] * 14,
            SimpleNamespace(return_segments=[]), SimpleNamespace(), "cup",
            cancel_requested=lambda: True,
        )


def test_holding_task_rejects_place_plan_before_any_hardware_calls():
    with pytest.raises(RuntimeError, match="place/release"):
        execute_grasp(SimpleNamespace(), [0.0]*14,
                      SimpleNamespace(place_steps=[object()]),
                      SimpleNamespace(hold_after_grasp=True), "bottle")
