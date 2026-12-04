"""Validate holding returns with an elevated transfer before descent."""

from __future__ import annotations

from dataclasses import dataclass
import math
from types import SimpleNamespace

import numpy as np

from x2_arm.config import ArmSide

from .grasp_constants import ARM_CENTERLINE_CLEARANCE
from .grasp_errors import GraspCancelled


@dataclass(frozen=True)
class _ReturnBounds:
    min_height: float
    max_forward: float
    min_side_distance: float
    tolerance: float


class _ReturnPathViolation(RuntimeError):
    pass


def solve_return_waypoint(node, target, seed, preparation, args, side,
                          cancel_requested=lambda: False):
    """Let the return axis follow known joint postures, not the grasp axis.

    Prefer a small orientation transition toward preparation. If that axis is
    not solvable, try retaining the previous axis or the preparation axis. Each
    trial prefers the preceding waypoint. If these guides fail, bounded position
    seeds provide a reachable axis; the caller validates the entire resulting
    joint-space segment with the existing return bounds.
    """
    solver = node.solver
    previous = np.asarray(seed, dtype=float)
    home = np.asarray(preparation, dtype=float)
    start_xyz = np.asarray(solver.fk_xyz(side, seed))
    home_xyz = np.asarray(solver.fk_xyz(side, preparation))
    distance = float(np.linalg.norm(home_xyz-start_xyz))
    step = float(np.linalg.norm(np.asarray(target)-start_xyz))
    fraction = min(1., step/distance) if distance > 1e-9 else 1.
    guide = previous + fraction*(home-previous)
    logger = node.node.get_logger()
    tried = []
    failures = []
    for name, joints in [('transition', guide), ('previous', previous), ('preparation', home)]:
        _check_canceled(cancel_requested)
        axis = np.asarray(solver.fk_axis(side, joints.tolist(), local_axis=(0.,0.,1.)))
        if any(np.allclose(axis, old, atol=1e-9, rtol=0.) for old in tried):
            continue
        tried.append(axis)
        result = solver.solve_axis(
            side=side, target_xyz=target, target_axis=axis.tolist(),
            current_arm_pos=seed,
            orientation_weight=args.grasp_axis_orientation_weight,
            orientation_eps=args.grasp_axis_orientation_eps,
        )
        if result.success:
            logger.info(f'回位中间点 IK success: strategy={name} xyz={target} '
                        f'axis={axis.tolist()} position_error={result.position_error_norm}')
            return result
        failures.append(f'{name}: position_error={result.position_error_norm} '
                        f'axis_error={result.orientation_error_norm}')
    # Preparation itself was solved with the forward grasp axis. In a tight
    # return that can make all three guides nearly identical. Find a reachable
    # posture near the previous joints, then use its actual axis as the guide.
    _check_canceled(cancel_requested)
    position_seeds = [previous, guide, home]
    offset = 0 if side == ArmSide.LEFT else 7
    for index in (offset+2, offset+3, offset+5, offset+6):
        for sign in (-1., 1.):
            candidate = previous.copy()
            candidate[index] += sign*args.ik_seed_perturbation
            position_seeds.append(np.asarray(solver.clip_arm_pos(candidate.tolist())))
    for seed_index, position_seed in enumerate(position_seeds, 1):
        _check_canceled(cancel_requested)
        posture = solver.solve_position(side=side, target_xyz=target,
                                        current_arm_pos=position_seed.tolist())
        if posture.success:
            axis = solver.fk_axis(side, posture.arm_pos, local_axis=(0.,0.,1.))
            _check_canceled(cancel_requested)
            result = solver.solve_axis(
                side=side, target_xyz=target, target_axis=list(axis),
                current_arm_pos=posture.arm_pos,
                orientation_weight=args.grasp_axis_orientation_weight,
                orientation_eps=args.grasp_axis_orientation_eps,
            )
            if result.success:
                logger.info(f'回位中间点 IK success: strategy=reachable_posture seed={seed_index} '
                            f'xyz={target} axis={list(axis)} position_error={result.position_error_norm}')
                return result
        failures.append(f'reachable_posture[{seed_index}]: {posture.message} error={posture.error_norm}')
    raise RuntimeError(f'回位中间点 IK failed: xyz={target} seed={seed} '
                       f'axes={[a.tolist() for a in tried]}; '+ '; '.join(failures))


def _check_canceled(cancel_requested) -> None:
    if cancel_requested():
        raise GraspCancelled("grasp goal canceled during return validation")


def _finite_joints(joints, label):
    values = np.asarray(joints, dtype=float)
    if values.shape != (14,) or not np.all(np.isfinite(values)):
        raise RuntimeError(f"{label}: expected 14 finite joint angles")
    return values


def _checked_joints(solver, joints, label):
    values = _finite_joints(joints, label)
    clipped = np.asarray(solver.clip_arm_pos(values.tolist()), dtype=float)
    if clipped.shape != (14,) or not np.array_equal(values, clipped):
        # FK and hardware publishing both clip inputs. Reject instead of checking
        # a different path or silently changing a planned IK waypoint.
        raise RuntimeError(f"{label}: joint angles exceed effective limits")
    return values


def _clip_measured_home(solver, joints, label):
    """Clip the measured start posture to model limits.

    Field ready poses can sit a few milliradians past URDF soft/hard stops
    (shoulder roll especially). Returning to the clipped pose is safe; rejecting
    the whole grasp is not.
    """
    values = _finite_joints(joints, label)
    return np.asarray(solver.clip_arm_pos(values.tolist()), dtype=float)


def _checked_fk(solver, side, joints, label):
    xyz = np.asarray(solver.fk_xyz(side, joints.tolist()), dtype=float)
    if xyz.shape != (3,) or not np.all(np.isfinite(xyz)):
        raise RuntimeError(f"{label}: FK returned invalid coordinates")
    return xyz


def _validate_segment(
    solver, start, goal, side, bounds, stage, cancel_requested
):
    delta = goal - start
    samples = max(20, int(math.ceil(float(np.max(np.abs(delta))) / 0.005)))
    side_sign = 1.0 if side == ArmSide.LEFT else -1.0
    # Both command backends use smoothstep along this same joint-space line.
    # Uniform spatial samples check the curve independently of its timing.
    for fraction in np.linspace(0.0, 1.0, samples + 1):
        _check_canceled(cancel_requested)
        xyz = _checked_fk(solver, side, start + fraction * delta, stage)
        if xyz[2] < bounds.min_height - bounds.tolerance:
            raise _ReturnPathViolation(
                f"{stage}: return path loses clearance "
                f"(z={xyz[2]:.4f}, minimum={bounds.min_height:.4f})"
            )
        if xyz[0] > bounds.max_forward + bounds.tolerance:
            raise _ReturnPathViolation(
                f"{stage}: return path swings forward "
                f"(x={xyz[0]:.4f}, maximum={bounds.max_forward:.4f})"
            )
        if side_sign * xyz[1] < bounds.min_side_distance - bounds.tolerance:
            raise _ReturnPathViolation(f"{stage}: return path crosses its centerline boundary")


def _cartesian_transfer(
    solver, start, target_xyz, side, bounds, stage, step_size,
    solve_waypoint, inactive, initial, cancel_requested,
):
    start_xyz = _checked_fk(solver, side, start, stage)
    distance = float(np.linalg.norm(target_xyz - start_xyz))
    steps = max(1, int(math.ceil(distance / step_size)))
    if steps > 128:
        raise RuntimeError(f"{stage}: return requires more than 128 waypoints")
    results = []
    previous = start
    for index in range(1, steps + 1):
        _check_canceled(cancel_requested)
        target = start_xyz + index / steps * (target_xyz - start_xyz)
        result = solve_waypoint(target.tolist(), previous.tolist())
        if not result.success:
            raise RuntimeError(f"{stage}: return waypoint IK failed")
        goal = _checked_joints(solver, result.arm_pos, stage)
        if not np.array_equal(goal[inactive], initial[inactive]):
            raise RuntimeError("holding return must not move the inactive arm")
        actual = _checked_fk(solver, side, goal, stage)
        if float(np.linalg.norm(actual - target)) > bounds.tolerance:
            raise RuntimeError(f"{stage}: return waypoint misses its Cartesian target")
        _validate_segment(solver, previous, goal, side, bounds, stage, cancel_requested)
        results.append(SimpleNamespace(arm_pos=goal.tolist()))
        previous = goal
    return results


def plan_holding_return(
    node, start_result, initial_arm_pos, retract_arm_pos, args, side,
    cancel_requested=lambda: False,
    *, solve_waypoint=None,
    relax_lift_clearance=False,
):
    """Reuse known joints when valid; never re-solve the initial joint posture."""
    _check_canceled(cancel_requested)
    solver = node.solver
    inactive = slice(7, 14) if side == ArmSide.LEFT else slice(0, 7)
    initial = _clip_measured_home(solver, initial_arm_pos, "return initial")
    # Lock inactive arm to clipped home before validating planned waypoints.
    start_vals = _finite_joints(start_result.arm_pos, "return start")
    clearance_vals = _finite_joints(retract_arm_pos, "return preparation")
    start_vals = np.array(start_vals, copy=True)
    clearance_vals = np.array(clearance_vals, copy=True)
    start_vals[inactive] = initial[inactive]
    clearance_vals[inactive] = initial[inactive]
    start = _checked_joints(solver, start_vals, "return start")
    clearance = _checked_joints(solver, clearance_vals, "return preparation")

    start_xyz = _checked_fk(solver, side, start, "return start")
    clearance_xyz = _checked_fk(solver, side, clearance, "return preparation")
    initial_xyz = _checked_fk(solver, side, initial, "return initial")
    tolerance = args.high_retract_position_tolerance
    side_sign = 1.0 if side == ArmSide.LEFT else -1.0
    # Stay above the lower high endpoint AND the minimum lift plane while
    # transferring back. Lowering begins after reaching the preparation X,
    # then the known preparation->home joint segment completes the return.
    # After placing the object, the hand may start on the table plane — do not
    # insist on the holding-lift clearance for that empty-hand rise home.
    floor = min(start_xyz[2], clearance_xyz[2])
    if not relax_lift_clearance:
        floor = max(floor, args.grasp_plane_z + args.min_post_grasp_lift)
    transfer_bounds = _ReturnBounds(
        min_height=floor,
        max_forward=max(start_xyz[0], clearance_xyz[0]),
        min_side_distance=min(
            ARM_CENTERLINE_CLEARANCE,
            side_sign * start_xyz[1],
            side_sign * clearance_xyz[1],
        ),
        tolerance=tolerance,
    )
    home_bounds = _ReturnBounds(
        min_height=min(clearance_xyz[2], initial_xyz[2]),
        max_forward=max(clearance_xyz[0], initial_xyz[0]),
        min_side_distance=min(
            ARM_CENTERLINE_CLEARANCE,
            side_sign * clearance_xyz[1],
            side_sign * initial_xyz[1],
        ),
        tolerance=tolerance,
    )
    _validate_segment(
        solver, clearance, initial, side, home_bounds,
        "returning", cancel_requested,
    )
    try:
        _validate_segment(
            solver, start, clearance, side, transfer_bounds,
            "returning_high", cancel_requested,
        )
    except _ReturnPathViolation as error:
        if hasattr(node, 'node'):
            node.node.get_logger().info(f'回位改用分段路径：{error}; '
                f'start_xyz={start_xyz.tolist()} preparation_xyz={clearance_xyz.tolist()}')
        if solve_waypoint is None:
            raise
        step_size = args.cartesian_step
        if not math.isfinite(step_size) or step_size <= 0:
            raise ValueError("cartesian_step must be finite and positive")
        def via_height(height, outward=False):
            elevated_xyz = clearance_xyz.copy()
            elevated_xyz[2] = height
            transfer = []
            transfer_start = start
            if outward:
                # Route around the folded-elbow inner workspace. Reuse the
                # existing standoff distance, keeping the original XYZ bounds.
                lateral = side_sign*(max(abs(start_xyz[1]), abs(clearance_xyz[1]))
                                     + args.standoff)
                outer_xyz = np.array([start_xyz[0], lateral, height])
                transfer = _cartesian_transfer(
                    solver, start, outer_xyz, side, transfer_bounds,
                    "returning_high", step_size, solve_waypoint, inactive, initial,
                    cancel_requested,
                )
                transfer_start = np.asarray(transfer[-1].arm_pos)
                elevated_xyz[1] = lateral
            transfer += _cartesian_transfer(
                solver, transfer_start, elevated_xyz, side, transfer_bounds,
                "returning_high", step_size, solve_waypoint, inactive, initial,
                cancel_requested,
            )
            elevated = np.asarray(transfer[-1].arm_pos, dtype=float)
            elevated_actual = _checked_fk(solver, side, elevated, "return elevation")
            descent_bounds = _ReturnBounds(
                min_height=min(elevated_actual[2], clearance_xyz[2]),
                max_forward=max(elevated_actual[0], clearance_xyz[0]),
                min_side_distance=min(
                    ARM_CENTERLINE_CLEARANCE,
                    side_sign * elevated_actual[1],
                    side_sign * clearance_xyz[1],
                ),
                tolerance=tolerance,
            )
            try:
                _validate_segment(
                    solver, elevated, clearance, side, descent_bounds,
                    "return_lowering", cancel_requested,
                )
                descent = [SimpleNamespace(arm_pos=clearance.tolist())]
            except _ReturnPathViolation:
                descent = _cartesian_transfer(
                    solver, elevated, clearance_xyz, side, descent_bounds,
                    "return_lowering", step_size, solve_waypoint, inactive, initial,
                    cancel_requested,
                )
                _validate_segment(
                    solver, np.asarray(descent[-1].arm_pos, dtype=float), clearance,
                    side, descent_bounds, "return_lowering", cancel_requested,
                )
                descent.append(SimpleNamespace(arm_pos=clearance.tolist()))
            return [
                ("returning_high", transfer),
                ("return_lowering", descent),
                ("returning", [SimpleNamespace(arm_pos=initial.tolist())]),
            ]
        failures = []
        heights = dict.fromkeys([max(start_xyz[2], clearance_xyz[2], transfer_bounds.min_height),
                                 transfer_bounds.min_height])
        for outward in ([False, True] if getattr(args, 'standoff', 0.) > 0. else [False]):
            for height in heights:
                try:
                    segments = via_height(height, outward)
                    if hasattr(node, 'node'):
                        node.node.get_logger().info(f'回位路径已选定：height={height:.6f} outward={outward}')
                    return segments
                except GraspCancelled:
                    raise
                except RuntimeError as error:
                    failures.append(f"height={height:.6f} outward={outward}: {error}")
                    if hasattr(node, 'node'):
                        node.node.get_logger().info('回位路径候选失败：'+failures[-1])
        raise RuntimeError('回位路径候选均失败；'+' | '.join(failures))
    # Endpoints have been checked against the same limits used by the publisher.
    # Lists are copied so later mutation of the input cannot change the plan.
    return [
        ("returning_high", [SimpleNamespace(arm_pos=clearance.tolist())]),
        ("returning", [SimpleNamespace(arm_pos=initial.tolist())]),
    ]
