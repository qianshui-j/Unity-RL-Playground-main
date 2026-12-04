from types import SimpleNamespace

import numpy as np
import pytest

from x2_arm.config import ArmSide
from x2_grasp.grasp_errors import GraspCancelled
from x2_grasp.grasp_parameters import DEFAULTS
from x2_grasp.grasp_planner import plan_grasp, plan_holding_return


def _joints(xyz, side):
    joints = [0.0] * 14
    offset = 0 if side == ArmSide.LEFT else 7
    joints[offset:offset + 3] = xyz
    return joints


def _setup(side=ArmSide.RIGHT, deform=lambda xyz: xyz):
    offset = 0 if side == ArmSide.LEFT else 7
    sign = 1.0 if side == ArmSide.LEFT else -1.0
    samples = []

    def fk(_side, joints):
        assert _side == side
        samples.append(list(joints))
        return deform(list(joints[offset:offset + 3]))

    def forbidden_ik(*args, **kwargs):
        raise AssertionError("return must not solve IK")

    solver = SimpleNamespace(
        fk_xyz=fk,
        fk_axis=lambda side,joints,local_axis: [0.,1.,0.] if local_axis==(0.,1.,0.) else [1.,0.,0.],
        solve_axis=forbidden_ik,
        clip_arm_pos=lambda joints: np.clip(joints, -1.0, 1.0).tolist(),
    )
    node = SimpleNamespace(solver=solver)
    args = SimpleNamespace(
        high_retract_position_tolerance=0.005,
        grasp_plane_z=0.25,
        min_post_grasp_lift=0.04,
    )
    initial = _joints([0.20, sign * 0.20, 0.40], side)
    clearance = _joints([0.17, sign * 0.20, 0.55], side)
    start = SimpleNamespace(arm_pos=_joints([0.40, sign * 0.30, 0.35], side))
    return node, args, initial, clearance, start, samples


@pytest.mark.parametrize("side", [ArmSide.LEFT, ArmSide.RIGHT])
def test_return_reuses_preparation_then_exact_initial_without_ik(side):
    node, args, initial, clearance, start, samples = _setup(side)
    segments = plan_holding_return(node, start, initial, clearance, args, side)
    assert [stage for stage, _ in segments] == ["returning_high", "returning"]
    assert segments[0][1][0].arm_pos == clearance
    assert segments[1][1][0].arm_pos == initial
    inactive = slice(7, 14) if side == ArmSide.LEFT else slice(0, 7)
    assert all(joints[inactive] == initial[inactive] for joints in samples)
    assert len(samples) >= 43
    initial[0] = clearance[0] = 0.9
    assert segments[-1][1][0].arm_pos != initial
    assert segments[0][1][0].arm_pos != clearance


def test_return_allows_curved_fk_path_above_clearance():
    def curve(xyz):
        if 0.20 < xyz[0] < 0.40:
            xyz[2] += 0.04 * np.sin(np.pi * (xyz[0] - 0.20) / 0.20)
        return xyz

    node, args, initial, clearance, start, _ = _setup(deform=curve)
    segments = plan_holding_return(node, start, initial, clearance, args, ArmSide.RIGHT)
    assert segments[-1][1][0].arm_pos == initial


@pytest.mark.parametrize("stage", ["transfer", "home"])
def test_return_rejects_downward_bowing_between_valid_endpoints(stage):
    def bow(xyz):
        if stage == "transfer" and 0.25 < xyz[0] < 0.35:
            xyz[2] -= 0.25
        if stage == "home" and 0.175 < xyz[0] < 0.195 and xyz[2] < 0.53:
            xyz[2] -= 0.25
        return xyz

    node, args, initial, clearance, start, _ = _setup(deform=bow)
    with pytest.raises(RuntimeError, match="loses clearance"):
        plan_holding_return(node, start, initial, clearance, args, ArmSide.RIGHT)


def test_return_rejects_forward_swing_during_final_posture_restoration():
    def swing(xyz):
        if 0.175 < xyz[0] < 0.195 and xyz[2] < 0.53:
            xyz[0] += 0.10
        return xyz

    node, args, initial, clearance, start, _ = _setup(deform=swing)
    with pytest.raises(RuntimeError, match="returning:.*swings forward"):
        plan_holding_return(node, start, initial, clearance, args, ArmSide.RIGHT)


@pytest.mark.parametrize("side", [ArmSide.LEFT, ArmSide.RIGHT])
def test_return_rejects_midline_swing(side):
    def swing(xyz):
        if 0.25 < xyz[0] < 0.35:
            xyz[1] = 0.0
        return xyz

    node, args, initial, clearance, start, _ = _setup(side, deform=swing)
    with pytest.raises(RuntimeError, match="centerline"):
        plan_holding_return(node, start, initial, clearance, args, side)


def test_return_does_not_accept_preparation_below_minimum_lift_plane():
    node, args, initial, clearance, start, _ = _setup()
    clearance[9] = 0.27
    with pytest.raises(RuntimeError, match="loses clearance"):
        plan_holding_return(node, start, initial, clearance, args, ArmSide.RIGHT)


@pytest.mark.parametrize("value", [float("nan"), float("inf")])
@pytest.mark.parametrize("endpoint", ["start", "clearance", "initial"])
def test_return_rejects_non_finite_joint_targets(endpoint, value):
    node, args, initial, clearance, start, _ = _setup()
    targets = {"start": start.arm_pos, "clearance": clearance, "initial": initial}
    targets[endpoint][10] = value
    with pytest.raises(RuntimeError, match="finite joint angles"):
        plan_holding_return(node, start, initial, clearance, args, ArmSide.RIGHT)


@pytest.mark.parametrize("endpoint", ["start", "clearance"])
def test_return_rejects_clipped_ik_waypoints(endpoint):
    node, args, initial, clearance, start, _ = _setup()
    targets = {"start": start.arm_pos, "clearance": clearance}
    targets[endpoint][10] = 1.01
    with pytest.raises(RuntimeError, match="effective limits"):
        plan_holding_return(node, start, initial, clearance, args, ArmSide.RIGHT)


def test_return_clips_measured_initial_past_limits():
    node, args, initial, clearance, start, _ = _setup()
    initial[10] = 1.01
    segments = plan_holding_return(node, start, initial, clearance, args, ArmSide.RIGHT)
    assert segments[-1][1][-1].arm_pos[10] == pytest.approx(1.0)


def test_return_rejects_wrong_joint_count():
    node, args, initial, clearance, start, _ = _setup()
    initial.pop()
    with pytest.raises(RuntimeError, match="14 finite"):
        plan_holding_return(node, start, initial, clearance, args, ArmSide.RIGHT)


def test_return_locks_inactive_arm_to_clipped_home():
    node, args, initial, clearance, start, _ = _setup()
    clearance[0] = 0.1
    segments = plan_holding_return(node, start, initial, clearance, args, ArmSide.RIGHT)
    for _stage, results in segments:
        for result in results:
            assert result.arm_pos[0] == initial[0]


def test_return_rejects_invalid_fk_inside_path():
    def invalid(xyz):
        if 0.25 < xyz[0] < 0.35:
            xyz[2] = float("nan")
        return xyz

    node, args, initial, clearance, start, _ = _setup(deform=invalid)
    with pytest.raises(RuntimeError, match="FK returned invalid"):
        plan_holding_return(node, start, initial, clearance, args, ArmSide.RIGHT)


def test_return_validation_honors_cancel_during_sampling():
    node, args, initial, clearance, start, samples = _setup()
    with pytest.raises(GraspCancelled):
        plan_holding_return(
            node, start, initial, clearance, args, ArmSide.RIGHT,
            lambda: len(samples) >= 8,
        )
    assert len(samples) == 8


def _return_waypoint_solver(side, calls):
    def solve(target, seed):
        calls.append((list(target), list(seed)))
        joints = list(seed)
        offset = 0 if side == ArmSide.LEFT else 7
        joints[offset:offset + 3] = target
        return SimpleNamespace(success=True, arm_pos=joints)
    return solve


@pytest.mark.parametrize("side", [ArmSide.LEFT, ArmSide.RIGHT])
def test_low_preparation_uses_high_transfer_before_descent(side):
    node, args, initial, clearance, start, samples = _setup(side)
    offset = 0 if side == ArmSide.LEFT else 7
    clearance[offset + 2] = 0.27
    initial[offset + 2] = 0.12
    args.cartesian_step = 0.015
    calls = []
    segments = plan_holding_return(
        node, start, initial, clearance, args, side,
        solve_waypoint=_return_waypoint_solver(side, calls),
    )
    assert [stage for stage, _ in segments] == ["returning_high", "return_lowering", "returning"]
    assert len(segments[0][1]) > 1
    assert all(result.arm_pos[offset + 2] >= args.grasp_plane_z + args.min_post_grasp_lift
               for result in segments[0][1])
    assert segments[0][1][-1].arm_pos[offset:offset + 2] == clearance[offset:offset + 2]
    assert segments[1][1][-1].arm_pos == clearance
    assert segments[2][1][-1].arm_pos == initial
    inactive = slice(7, 14) if side == ArmSide.LEFT else slice(0, 7)
    assert all(joints[inactive] == initial[inactive] for joints in samples)
    assert all(target[2] >= 0.29 for target, _ in calls)


def test_valid_known_return_never_calls_waypoint_solver():
    node, args, initial, clearance, start, _ = _setup()
    def forbidden(*args):
        raise AssertionError("valid return must reuse known joints")
    plan_holding_return(node, start, initial, clearance, args, ArmSide.RIGHT,
                        solve_waypoint=forbidden)


@pytest.mark.parametrize("problem", ["failed", "inactive", "nan", "clipped", "missed"])
def test_unsafe_return_waypoint_is_rejected(problem):
    node, args, initial, clearance, start, _ = _setup()
    clearance[9] = 0.27
    args.cartesian_step = 0.015
    solve = _return_waypoint_solver(ArmSide.RIGHT, [])
    def invalid(target, seed):
        result = solve(target, seed)
        if problem == "failed":
            result.success = False
        elif problem == "inactive":
            result.arm_pos[0] = 0.1
        elif problem == "nan":
            result.arm_pos[10] = float("nan")
        elif problem == "clipped":
            result.arm_pos[10] = 1.1
        else:
            result.arm_pos[7] += 0.01
        return result
    with pytest.raises(RuntimeError, match="IK failed|inactive arm|finite joint|effective limits|Cartesian target"):
        plan_holding_return(node, start, initial, clearance, args, ArmSide.RIGHT,
                            solve_waypoint=invalid)


def test_fallback_still_rejects_interior_clearance_violation():
    def bow(xyz):
        if 0.267 < xyz[0] < 0.268:
            xyz[2] -= 0.20
        return xyz
    node, args, initial, clearance, start, _ = _setup(deform=bow)
    clearance[9] = 0.27
    args.cartesian_step = 0.02
    with pytest.raises(RuntimeError, match="loses clearance"):
        plan_holding_return(node, start, initial, clearance, args, ArmSide.RIGHT,
                            solve_waypoint=_return_waypoint_solver(ArmSide.RIGHT, []))


def test_descent_uses_checked_cartesian_steps_when_joint_path_bows_forward():
    def bow(xyz):
        if 0.27 < xyz[2] < 0.35:
            xyz[0] += 0.10 * np.sin(np.pi * (xyz[2] - 0.27) / 0.08)
        return xyz
    node, args, initial, clearance, start, _ = _setup(deform=bow)
    clearance[9], initial[9] = 0.27, 0.12
    args.cartesian_step = 0.015
    solve = _return_waypoint_solver(ArmSide.RIGHT, [])
    def inverse(target, seed):
        result = solve(target, seed)
        result.arm_pos[7] -= bow([0.0, target[1], target[2]])[0]
        return result
    segments = plan_holding_return(node, start, initial, clearance, args, ArmSide.RIGHT,
                                   solve_waypoint=inverse)
    descent = segments[1][1]
    assert len(descent) > 2
    assert descent[-1].arm_pos == clearance
    assert segments[-1][1][-1].arm_pos == initial


def test_invalid_home_path_does_not_attempt_fallback():
    def swing(xyz):
        if 0.175 < xyz[0] < 0.195:
            xyz[0] += 0.10
        return xyz
    node, args, initial, clearance, start, _ = _setup(deform=swing)
    clearance[9] = 0.27
    calls = []
    with pytest.raises(RuntimeError, match="returning:.*swings forward"):
        plan_holding_return(node, start, initial, clearance, args, ArmSide.RIGHT,
                            solve_waypoint=_return_waypoint_solver(ArmSide.RIGHT, calls))
    assert not calls


def test_fallback_cancellation_interrupts_before_next_ik():
    node, args, initial, clearance, start, _ = _setup()
    clearance[9] = 0.27
    args.cartesian_step = 0.015
    calls = []
    with pytest.raises(GraspCancelled):
        plan_holding_return(
            node, start, initial, clearance, args, ArmSide.RIGHT,
            lambda: len(calls) == 2,
            solve_waypoint=_return_waypoint_solver(ArmSide.RIGHT, calls),
        )
    assert len(calls) == 2


@pytest.mark.parametrize("step", [0.0, -0.01, float("nan"), float("inf"), 0.0001])
def test_return_waypoint_work_is_bounded(step):
    node, args, initial, clearance, start, _ = _setup()
    clearance[9] = 0.27
    args.cartesian_step = step
    calls = []
    with pytest.raises((RuntimeError, ValueError), match="cartesian_step|128 waypoints"):
        plan_holding_return(node, start, initial, clearance, args, ArmSide.RIGHT,
                            solve_waypoint=_return_waypoint_solver(ArmSide.RIGHT, calls))
    assert not calls


@pytest.mark.parametrize("side", [ArmSide.LEFT, ArmSide.RIGHT])
def test_full_plan_returns_home_when_fixed_axis_home_ik_is_unreachable(side):
    node, _, initial, _, _, _ = _setup(side)
    solved_targets = []
    offset = 0 if side == ArmSide.LEFT else 7
    sign = 1.0 if side == ArmSide.LEFT else -1.0

    def solve_axis(*, target_xyz, current_arm_pos, **kwargs):
        # A valid initial joint posture need not admit the grasp-axis constraint.
        # Do not re-solve the mock home XYZ (0.20, ±0.20, 0.40) as a grasp target.
        assert not (
            abs(target_xyz[0] - 0.20) < 1e-9
            and abs(target_xyz[2] - 0.40) < 1e-9
        )
        solved_targets.append(list(target_xyz))
        joints = list(current_arm_pos)
        joints[offset:offset + 3] = target_xyz
        return SimpleNamespace(
            success=True, arm_pos=joints,
            position_error_norm=0.0, orientation_error_norm=0.0,
        )

    node.solver.solve_axis = solve_axis
    node.node = SimpleNamespace(get_logger=lambda: SimpleNamespace(
        info=lambda message: None, warning=lambda message: None,
    ))
    args = SimpleNamespace(**{**DEFAULTS, "arm_side": side.value})
    plan = plan_grasp(
        node, initial, [0.36, sign * 0.20, 0.25], args, "grounding"
    )
    assert solved_targets
    assert plan.lift_steps and plan.high_retract_steps
    assert plan.return_segments[0][1][0].arm_pos == plan.retract_arm_pos
    assert plan.return_segments[-1][1][0].arm_pos == initial


@pytest.fixture(params=["python", "native"])
def real_solver(request):
    pytest.importorskip("pinocchio")
    from x2_arm import X2IKConfig, create_ik_solver, native_backend_available

    if request.param == "native" and not native_backend_available():
        pytest.skip("native IK extension is not built")
    return create_ik_solver(X2IKConfig.default_omnipicker(), backend=request.param)


@pytest.mark.parametrize("side", list(ArmSide))
def test_real_urdf_return_passes_along_executed_smoothstep(real_solver, side, monkeypatch):
    from x2_arm.trajectory import interpolate_arm_pos

    solver = real_solver
    initial = solver.ready_arm_pos()
    initial_xyz = solver.fk_xyz(side, initial)
    preparation = solver.solve_position(
        side,
        [initial_xyz[0] - 0.01, initial_xyz[1], initial_xyz[2] + 0.02],
        initial,
    )
    assert preparation.success
    start = solver.solve_position(
        side,
        [initial_xyz[0] + 0.02, initial_xyz[1], initial_xyz[2] + 0.02],
        preparation.arm_pos,
    )
    assert start.success
    args = SimpleNamespace(
        grasp_plane_z=initial_xyz[2] - 0.04,
        min_post_grasp_lift=0.04,
        high_retract_position_tolerance=0.005,
    )

    def forbidden_ik(*args, **kwargs):
        raise AssertionError("return must use known joints, not re-solve IK")

    monkeypatch.setattr(solver, "solve_axis", forbidden_ik)
    monkeypatch.setattr(solver, "solve_position", forbidden_ik)
    segments = plan_holding_return(
        SimpleNamespace(solver=solver), start, initial, preparation.arm_pos, args, side
    )
    assert segments[-1][1][0].arm_pos == initial
    previous = start.arm_pos
    inactive = slice(7, 14) if side == ArmSide.LEFT else slice(0, 7)
    for stage, results in segments:
        goal = results[0].arm_pos
        xyz_start = solver.fk_xyz(side, previous)
        xyz_goal = solver.fk_xyz(side, goal)
        minimum_height = min(xyz_start[2], xyz_goal[2])
        if stage == "returning_high":
            minimum_height = max(minimum_height, initial_xyz[2])
        for waypoint in interpolate_arm_pos(previous, goal, duration=4.0):
            assert waypoint.arm_pos[inactive] == initial[inactive]
            xyz = solver.fk_xyz(side, waypoint.arm_pos)
            assert xyz[2] >= minimum_height - 0.005
            assert xyz[0] <= max(xyz_start[0], xyz_goal[0]) + 0.005
        previous = goal


@pytest.mark.parametrize("side", list(ArmSide))
def test_real_urdf_return_clips_measured_home_past_limits(real_solver, side):
    solver = real_solver
    home = solver.ready_arm_pos()
    measured = list(home)
    # Wrist roll past the soft stop barely moves FK, so path checks still pass.
    index = 6 if side == ArmSide.LEFT else 13
    measured[index] = solver.effective_joint_limits_for_arm_pos()[index][2] + 0.001
    args = SimpleNamespace(
        high_retract_position_tolerance=0.005,
        grasp_plane_z=0.18,
        min_post_grasp_lift=0.04,
        cartesian_step=0.02,
    )
    segments = plan_holding_return(
        SimpleNamespace(solver=solver),
        SimpleNamespace(arm_pos=home),
        measured,
        home,
        args,
        side,
    )
    clipped = solver.clip_arm_pos(measured)
    assert segments[-1][1][-1].arm_pos == clipped


@pytest.mark.parametrize("side", list(ArmSide))
def test_recorded_low_table_grasp_returns_high_then_exact_home(real_solver, side):
    from x2_arm.trajectory import interpolate_arm_pos
    initial = [
        0.3904886245727539, -0.022338390350341797, -0.009490966796875,
        -1.1758756637573242, 0.011408805847167969, -0.00019073486328125,
        0.01201629638671875, 0.3979668617248535, 0.016969680786132812,
        0.011408805847167969, -1.1689724922180176, 0.001438140869140625,
        0.00133514404296875, -0.00514984130859375,
    ]
    if side == ArmSide.LEFT:
        initial = [-value for value in initial[7:]] + [-value for value in initial[:7]]
        initial[0] = abs(initial[0])
        initial[3] = -abs(initial[3])
        initial[7] = abs(initial[7])
        initial[10] = -abs(initial[10])
    sign = 1.0 if side == ArmSide.LEFT else -1.0
    node = SimpleNamespace(solver=real_solver, node=SimpleNamespace(get_logger=lambda: SimpleNamespace(
        info=lambda message: None, warning=lambda message: None,
    )))
    args = SimpleNamespace(**{**DEFAULTS, "arm_side": side.value,
                              "grasp_plane_z": 0.18223001108115544,
                              "post_grasp_lift": 0.05, "min_post_grasp_lift": 0.04,
                              # Keep object held high (skip place-down) for this regression.
                              "place_clearance": 0.05, "gripper_reach": 0.11})
    plan = plan_grasp(node, initial, [0.366058337413129, sign * 0.1356212939927761,
                                     0.19272434624304136], args, "grounding")
    assert not plan.place_steps
    assert [stage for stage, _ in plan.return_segments] == ["returning_high", "return_lowering", "returning"]
    assert plan.return_segments[-1][1][-1].arm_pos == initial
    previous = plan.high_retract_steps[-1].arm_pos if plan.high_retract_steps else plan.post_grasp.arm_pos
    inactive = slice(7, 14) if side == ArmSide.LEFT else slice(0, 7)
    for stage, results in plan.return_segments:
        for result in results:
            start_xyz = real_solver.fk_xyz(side, previous)
            goal_xyz = real_solver.fk_xyz(side, result.arm_pos)
            minimum = min(start_xyz[2], goal_xyz[2])
            if stage == "returning_high":
                minimum = args.grasp_plane_z + args.min_post_grasp_lift
            for waypoint in interpolate_arm_pos(previous, result.arm_pos, duration=4.0 / len(results)):
                xyz = real_solver.fk_xyz(side, waypoint.arm_pos)
                assert waypoint.arm_pos[inactive] == initial[inactive]
                assert xyz[2] >= minimum - args.high_retract_position_tolerance
                assert xyz[0] <= max(start_xyz[0], goal_xyz[0]) + args.high_retract_position_tolerance
            previous = result.arm_pos


def test_return_waypoint_transitions_axis_from_known_postures():
    from x2_grasp.holding_return import solve_return_waypoint
    node,args,initial,clearance,start,_ = _setup()
    seed=_joints([.4,-.2,.4],ArmSide.RIGHT)
    preparation=_joints([.2,-.2,.4],ArmSide.RIGHT)
    preparation[12]=1.
    calls=[]
    node.solver.fk_axis=lambda side,joints,local_axis: [0.,np.sin(joints[12]),np.cos(joints[12])]
    def solve(**kwargs):
        calls.append(kwargs)
        return SimpleNamespace(success=True,position_error_norm=0.,arm_pos=seed)
    node.solver.solve_axis=solve
    node.node=SimpleNamespace(get_logger=lambda:SimpleNamespace(info=lambda text:None))
    args.grasp_axis_orientation_weight=.5;args.grasp_axis_orientation_eps=.087
    solve_return_waypoint(node,[.3,-.2,.4],seed,preparation,args,ArmSide.RIGHT)
    assert len(calls)==1 and calls[0]['current_arm_pos']==seed
    assert calls[0]['target_axis']==pytest.approx([0.,np.sin(.5),np.cos(.5)])
    with pytest.raises(GraspCancelled):
        solve_return_waypoint(node,[.3,-.2,.4],seed,preparation,args,ArmSide.RIGHT,lambda:True)
    assert len(calls)==1


@pytest.mark.parametrize('outcome',['shorter','none','cancel'])
def test_complete_holding_plan_chooses_only_connected_retract_prefix(monkeypatch,outcome):
    import x2_grasp.grasp_planner as planner
    node,args,initial,clearance,start,_ = _setup()
    node.node=SimpleNamespace(get_logger=lambda:SimpleNamespace(info=lambda text:None,warning=lambda text:None))
    def solve_axis(**kwargs):
        return SimpleNamespace(success=True,arm_pos=_joints(kwargs['target_xyz'],ArmSide.RIGHT),
            position_error_norm=0.,orientation_error_norm=0.)
    node.solver.solve_axis=solve_axis
    candidates=[SimpleNamespace(arm_pos=_joints([x,-.2,.35],ArmSide.RIGHT)) for x in [.28,.24]]
    monkeypatch.setattr(planner,'solve_high_retract_segment',lambda *a,**kw:candidates)
    attempts=[]
    def returning(node,result,initial,preparation,*a,**kw):
        attempts.append(node.solver.fk_xyz(ArmSide.RIGHT,result.arm_pos))
        if outcome=='cancel':raise GraspCancelled('cancel during return')
        if outcome=='none' or len(attempts)==1:raise RuntimeError('synthetic return IK failed')
        return [('returning',[SimpleNamespace(arm_pos=initial)])]
    monkeypatch.setattr(planner,'plan_holding_return',returning)
    args=SimpleNamespace(**{**DEFAULTS,'hold_after_grasp':True,'arm_side':'right'})
    if outcome=='shorter':
        plan=planner.plan_grasp(node,initial,[.36,-.2,.25],args,'grounding')
        assert plan.high_retract_steps==candidates[:1]
        assert attempts==[[.24,-.2,.35],[.28,-.2,.35]]
        assert not plan.place_steps
    else:
        with pytest.raises(GraspCancelled if outcome=='cancel' else RuntimeError,
                           match='cancel' if outcome=='cancel' else '全部候选'):
            planner.plan_grasp(node,initial,[.36,-.2,.25],args,'grounding')
        assert len(attempts)==(1 if outcome=='cancel' else 3)
