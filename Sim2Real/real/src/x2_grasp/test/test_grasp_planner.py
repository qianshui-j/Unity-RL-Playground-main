import math
from types import SimpleNamespace

from x2_arm.config import ArmSide
import pytest

from x2_grasp.grasp_planner import (
    check_reachable,
    ik_seed_candidates,
    level_grasp_rpy,
    plan_grasp,
    validate_target,
)


class _Logger:
    def info(self, _message):
        pass

    def warning(self, _message):
        pass


class _Solver:
    @staticmethod
    def clip_arm_pos(arm_pos):
        return list(arm_pos)


class _Node:
    def __init__(self):
        self.solver = _Solver()
        self.node = SimpleNamespace(get_logger=lambda: _Logger())


def _plan(side, state):
    result = SimpleNamespace(arm_pos=state)
    return SimpleNamespace(
        side=side,
        retract_arm_pos=state,
        pre_grasp=result,
        approach_steps=[result],
        lift_steps=[result],
        high_retract_steps=[],
        return_segments=[],
    )


def test_ik_seed_candidates_only_perturb_selected_arm():
    node = _Node()
    primary = [float(value) for value in range(14)]

    for side, unchanged in (
        (ArmSide.LEFT, slice(7, 14)),
        (ArmSide.RIGHT, slice(0, 7)),
    ):
        candidates = list(
            ik_seed_candidates(node, primary, primary, 0.12, side)
        )

        # primary + 4 joints * 2 directions (yaw/elbow/pitch/roll)
        assert len(candidates) == 9
        assert all(candidate[unchanged] == primary[unchanged] for candidate in candidates)


def test_level_grasp_rpy_keeps_forward_reach_and_horizontal_fingers():
    assert level_grasp_rpy([0.0, 0.2, 0.9]) == pytest.approx(
        [0.0, math.pi / 2, 0.0]
    )
    roll, pitch, yaw = level_grasp_rpy([0.0, -0.9, 0.4])
    assert roll == pytest.approx(0.0)
    assert pitch == pytest.approx(-math.pi / 2)
    assert abs(abs(yaw) - math.pi) < 1e-9


def test_ik_seed_candidates_keep_primary_before_level_wrist_bias():
    node = _Node()
    primary = [0.1] * 14
    candidates = list(
        ik_seed_candidates(
            node, primary, primary, 0.12, ArmSide.RIGHT,
            wrist_pitch=0.0, wrist_roll=0.0,
        )
    )
    assert candidates[0] == primary
    assert candidates[1][12] == pytest.approx(0.0)  # right wrist pitch
    assert candidates[1][13] == pytest.approx(0.0)  # right wrist roll


def test_ik_seed_candidates_are_generated_lazily():
    node = _Node()
    calls = []
    node.solver.clip_arm_pos = lambda candidate: calls.append(candidate) or candidate
    primary = [0.0] * 14

    candidates = iter(
        ik_seed_candidates(node, primary, primary, 0.12, ArmSide.RIGHT)
    )

    assert next(candidates) == primary
    assert calls == []
    next(candidates)
    assert len(calls) == 1


def test_reachability_is_mirrored_for_left_and_right_arms():
    args = SimpleNamespace()
    check_reachable([0.3, -0.2, 0.3], [0.3, -0.2, 0.2], args, "test", ArmSide.RIGHT)
    check_reachable([0.3, 0.2, 0.3], [0.3, 0.2, 0.2], args, "test", ArmSide.LEFT)

    with pytest.raises(RuntimeError, match="右臂"):
        check_reachable(
            [0.3, 0.2, 0.3], [0.3, 0.2, 0.2], args, "test", ArmSide.RIGHT
        )
    with pytest.raises(RuntimeError, match="左臂"):
        check_reachable(
            [0.3, -0.2, 0.3], [0.3, -0.2, 0.2], args, "test", ArmSide.LEFT
        )


def test_target_validation_accepts_left_workspace():
    validate_target([0.3, 0.4, 0.2], "base_link", "test")


@pytest.mark.parametrize("holding", [False, True])
def test_fetch_holding_mode_skips_release_plan_and_keeps_return_clearance(monkeypatch, holding):
    import x2_grasp.grasp_planner as planner
    from x2_grasp.grasp_parameters import DEFAULTS
    args = SimpleNamespace(**{**DEFAULTS, "hold_after_grasp": holding})
    result = SimpleNamespace(arm_pos=[0.0] * 14, success=True)
    node = _Node()
    node.solver.fk_xyz = lambda *a: [0.20, -0.20, 0.30]
    monkeypatch.setattr(planner, "check_reachable", lambda *a: None)
    monkeypatch.setattr(planner, "solve_grasp_axis", lambda *a, **kw: result)
    stages = []
    def segment(*a, **kw):
        stages.append(a[6])
        return [result]
    monkeypatch.setattr(planner, "solve_cartesian_segment", segment)
    monkeypatch.setattr(planner, "solve_lift_steps", lambda *a: ([result], 0.08))
    monkeypatch.setattr(planner, "solve_high_retract_segment", lambda *a: [result])
    return_options = []
    def returning(*a, **kw):
        return_options.append(kw["relax_lift_clearance"])
        return [("returning", [result])]
    monkeypatch.setattr(planner, "plan_holding_return", returning)
    plan = planner._plan_grasp_for_side(node, [0.0]*14, [0.40, -0.20, 0.20],
                                       args, "grounding", ArmSide.RIGHT)
    assert bool(plan.place_steps) is not holding
    assert ("放下" in stages) is not holding
    assert return_options == [not holding]


def test_auto_arm_selection_uses_plan_with_less_joint_travel(monkeypatch):
    current = [0.0] * 14

    def fake_plan(_node, _current, _target, _args, _source, side, *_rest):
        distance = 0.1 if side == ArmSide.LEFT else 0.4
        state = list(current)
        active = slice(0, 7) if side == ArmSide.LEFT else slice(7, 14)
        state[active] = [distance] * 7
        return _plan(side, state)

    monkeypatch.setattr(
        "x2_grasp.grasp_planner._plan_grasp_for_side", fake_plan
    )

    plan = plan_grasp(
        _Node(),
        current,
        [0.3, 0.2, 0.2],
        SimpleNamespace(arm_side="auto"),
        "grounding",
    )

    assert plan.side == ArmSide.LEFT
    assert plan.selection_cost < 1.0


def test_auto_arm_selection_falls_back_when_preferred_side_fails(monkeypatch):
    current = [0.0] * 14

    def fake_plan(_node, _current, _target, _args, _source, side, *_rest):
        if side == ArmSide.LEFT:
            raise RuntimeError("left unreachable")
        return _plan(side, list(current))

    monkeypatch.setattr(
        "x2_grasp.grasp_planner._plan_grasp_for_side", fake_plan
    )

    plan = plan_grasp(
        _Node(),
        current,
        [0.3, 0.2, 0.2],
        SimpleNamespace(arm_side="auto"),
        "grounding",
    )

    assert plan.side == ArmSide.RIGHT
