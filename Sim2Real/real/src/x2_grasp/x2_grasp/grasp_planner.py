"""Pure grasp geometry checks and staged IK planning."""

from __future__ import annotations

import math
from types import SimpleNamespace

import numpy as np

from x2_arm.config import ArmSide

from .grasp_constants import (
    ARM_CENTERLINE_CLEARANCE,
    GRASP_AXIS_WORLD,
    GRASP_X_REACHABLE,
    SOURCE_LABELS,
    TARGET_X_RANGE,
    TARGET_Y_RANGE,
    TARGET_Z_RANGE,
)
from .grasp_errors import GraspCancelled
from .holding_return import plan_holding_return, solve_return_waypoint as solve_holding_waypoint


def _check_canceled(cancel_requested) -> None:
    if cancel_requested():
        raise GraspCancelled("grasp goal canceled during IK planning")


def validate_target(xyz, frame_id, source_label):
    if frame_id and frame_id != "base_link":
        raise RuntimeError(
            f"{source_label}目标向量坐标系为 {frame_id}，本节点只接受 base_link"
        )
    if len(xyz) != 3 or not all(math.isfinite(value) for value in xyz):
        raise RuntimeError(f"{source_label}目标向量必须包含三个有限值：{xyz}")
    for value, (low, high), axis in zip(
        xyz, (TARGET_X_RANGE, TARGET_Y_RANGE, TARGET_Z_RANGE), "XYZ"
    ):
        if not low <= value <= high:
            raise RuntimeError(
                f"{source_label}目标 {axis}={value:.3f} m "
                f"超出安全范围 [{low}, {high}]"
            )


def check_reachable(grasp_xyz, target_xyz, args, source_label, side):
    grasp_x, grasp_y = grasp_xyz[0], grasp_xyz[1]
    low_x, high_x = GRASP_X_REACHABLE
    problems = []
    if side == ArmSide.RIGHT and grasp_y > -ARM_CENTERLINE_CLEARANCE:
        problems.append(
            f"抓取点 Y={grasp_y:.3f} 比右臂可达上限 "
            f"{-ARM_CENTERLINE_CLEARANCE:.2f} 更靠中线"
        )
    if side == ArmSide.LEFT and grasp_y < ARM_CENTERLINE_CLEARANCE:
        problems.append(
            f"抓取点 Y={grasp_y:.3f} 比左臂可达下限 "
            f"{ARM_CENTERLINE_CLEARANCE:.2f} 更靠中线"
        )
    if grasp_x > high_x:
        problems.append(
            f"抓取点 X={grasp_x:.3f} 超出{side.value}臂前伸极限 {high_x:.2f}"
        )
    if grasp_x < low_x:
        problems.append(
            f"抓取点 X={grasp_x:.3f} 低于{side.value}臂近身极限 {low_x:.2f}"
        )
    if problems:
        raise RuntimeError(
            f"{source_label}目标不可达（抓取点={grasp_xyz}，视觉目标={target_xyz}）："
            + "；".join(problems)
        )


def level_grasp_rpy(finger_axis_world):
    """RPY with tool +Z along base +X and the finger opening kept horizontal.

    ``finger_axis_world`` is the gripper opening axis (tool +Y). Its Y sign
    chooses which way is up so the hand is leveled in place instead of flipped.
    """
    finger = np.asarray(list(finger_axis_world), dtype=float)
    sign = 1.0 if float(finger[1]) >= 0.0 else -1.0
    z_axis = np.array([1.0, 0.0, 0.0])
    y_axis = np.array([0.0, sign, 0.0])
    x_axis = np.cross(y_axis, z_axis)
    return _rpy_from_rotation(np.column_stack((x_axis, y_axis, z_axis)))


def _rpy_from_rotation(rotation):
    """Match pinocchio ``rpy::matrixToRpy`` (R = Rz(yaw) Ry(pitch) Rx(roll))."""
    pitch = math.asin(max(-1.0, min(1.0, -float(rotation[2, 0]))))
    if abs(math.cos(pitch)) > 1e-6:
        roll = math.atan2(float(rotation[2, 1]), float(rotation[2, 2]))
        yaw = math.atan2(float(rotation[1, 0]), float(rotation[0, 0]))
    else:
        roll = 0.0
        yaw = math.atan2(-float(rotation[0, 1]), float(rotation[1, 1]))
    return [roll, pitch, yaw]


def _finger_tilt(node, side, arm_pos):
    finger = node.solver.fk_axis(side, arm_pos, local_axis=(0.0, 1.0, 0.0))
    return abs(float(finger[2])), finger


def _level_hand_pose(node, axis_result, side, target_xyz, args, description):
    """Roll the palm level about the approach axis without moving the TCP."""
    before, finger = _finger_tilt(node, side, axis_result.arm_pos)
    if before < 0.05:
        return axis_result
    pose = node.solver.solve_pose(
        side=side,
        target_xyz=target_xyz,
        target_rpy=level_grasp_rpy(finger),
        current_arm_pos=axis_result.arm_pos,
        orientation_weight=getattr(args, "grasp_axis_orientation_weight", 0.5),
        orientation_eps=0.05,
    )
    if not getattr(pose, "success", False) or pose.position_error_norm > 5e-4:
        node.node.get_logger().warning(
            f"{description} 掌面调平未采用；tilt={before:.3f}"
        )
        return axis_result
    after, _finger = _finger_tilt(node, side, pose.arm_pos)
    forward = node.solver.fk_axis(side, pose.arm_pos, local_axis=(0.0, 0.0, 1.0))
    if after + 0.02 >= before or float(forward[0]) < 0.98:
        node.node.get_logger().warning(
            f"{description} 掌面调平未改善；tilt {before:.3f}->{after:.3f}"
        )
        return axis_result
    node.node.get_logger().info(
        f"{description} 掌面调平 tilt {before:.3f}->{after:.3f}"
    )
    return SimpleNamespace(
        **vars(pose),
        joint_travel=getattr(axis_result, "joint_travel", None),
        seed_index=getattr(axis_result, "seed_index", None),
    )


def _apply_wrist_bias(seed, side, wrist_pitch, wrist_roll, clip):
    offset = 0 if side == ArmSide.LEFT else 7
    candidate = list(seed)
    changed = False
    if wrist_pitch is not None:
        candidate[offset + 5] = float(wrist_pitch)
        changed = True
    if wrist_roll is not None:
        candidate[offset + 6] = float(wrist_roll)
        changed = True
    if not changed:
        return candidate
    return clip(candidate)


def ik_seed_candidates(
    node,
    primary,
    retract,
    perturbation,
    side=ArmSide.RIGHT,
    *,
    wrist_pitch=None,
    wrist_roll=None,
):
    """Yield IK seeds; keep the live arm seed first so leveling bias cannot steal accuracy."""
    clip = node.solver.clip_arm_pos
    primary = list(primary)
    # Current posture first: forced wrist=0 seeds were making the fingers miss.
    yield primary
    biased = _apply_wrist_bias(primary, side, wrist_pitch, wrist_roll, clip)
    if biased != primary:
        yield biased
    # Extra level-ish wrist pitches help when free roll tips the hand.
    offset = 0 if side == ArmSide.LEFT else 7
    if wrist_pitch is not None:
        for pitch in (-0.25, 0.25):
            if abs(pitch - float(wrist_pitch)) < 1e-9:
                continue
            candidate = list(biased)
            candidate[offset + 5] = pitch
            candidate = clip(candidate)
            if candidate != biased and candidate != primary:
                yield candidate
    if any(abs(a - b) > 1e-9 for a, b in zip(primary, retract)):
        yield _apply_wrist_bias(retract, side, wrist_pitch, wrist_roll, clip)
    for index in (offset + 2, offset + 3, offset + 5, offset + 6):
        for direction in (-1.0, 1.0):
            candidate = list(primary)
            candidate[index] += direction * perturbation
            yield clip(candidate)


def solve_grasp_axis(
    node,
    target_xyz,
    current_arm_pos,
    retract_arm_pos,
    args,
    description,
    side=ArmSide.RIGHT,
    approximate_position_tolerance=None,
    approximate_axis_tolerance=None,
    cancel_requested=lambda: False,
    *,
    apply_wrist_bias=True,
    level_hand=False,
):
    results = []
    use_wrist_bias = bool(
        apply_wrist_bias and getattr(args, "grasp_wrist_bias", False)
    )
    wrist_pitch = (
        getattr(args, "grasp_wrist_pitch", None) if use_wrist_bias else None
    )
    wrist_roll = (
        getattr(args, "grasp_wrist_roll", None) if use_wrist_bias else None
    )
    for seed_index, seed in enumerate(
        ik_seed_candidates(
            node,
            current_arm_pos,
            retract_arm_pos,
            args.ik_seed_perturbation,
            side,
            wrist_pitch=wrist_pitch,
            wrist_roll=wrist_roll,
        ),
        1,
    ):
        _check_canceled(cancel_requested)
        result = node.solver.solve_axis(
            side=side,
            target_xyz=target_xyz,
            target_axis=GRASP_AXIS_WORLD,
            current_arm_pos=seed,
            orientation_weight=args.grasp_axis_orientation_weight,
            orientation_eps=args.grasp_axis_orientation_eps,
        )
        results.append(result)
        if result.success:
            joint_travel = float(
                np.linalg.norm(
                    np.asarray(result.arm_pos[_arm_slice(side)])
                    - np.asarray(current_arm_pos[_arm_slice(side)])
                )
            )
            result = SimpleNamespace(
                **vars(result), joint_travel=joint_travel, seed_index=seed_index
            )
            node.node.get_logger().info(
                f"{description} IK success; seed={seed_index}; "
                f"position_error={result.position_error_norm}; "
                f"axis_error={result.orientation_error_norm}"
            )
            if level_hand:
                result = _level_hand_pose(
                    node, result, side, target_xyz, args, description
                )
            return result

    if (
        approximate_position_tolerance is not None
        and approximate_axis_tolerance is not None
    ):
        acceptable = [
            (index, result)
            for index, result in enumerate(results, 1)
            if result.position_error_norm <= approximate_position_tolerance
            and result.orientation_error_norm <= approximate_axis_tolerance
        ]
        if acceptable:
            seed_index, best = min(
                acceptable,
                key=lambda item: (
                    item[1].position_error_norm / approximate_position_tolerance
                    + item[1].orientation_error_norm / approximate_axis_tolerance
                ),
            )
            return SimpleNamespace(
                **vars(best),
                seed_index=seed_index,
                accepted_approximate=True,
            )

    best = min(
        results,
        key=lambda result: (
            result.position_error_norm,
            result.orientation_error_norm,
        ),
    )
    raise RuntimeError(
        f"{description} IK failed after {len(results)} seeds: {best.message}; "
        f"position_error={best.position_error_norm}; "
        f"axis_error={best.orientation_error_norm}"
    )


def solve_lift_steps(
    node, grasp_xyz, grasp_result, retract_arm_pos, args, cancel_requested, side
):
    results = []
    achieved = 0.0
    while achieved + 1e-9 < args.post_grasp_lift:
        _check_canceled(cancel_requested)
        next_height = min(args.post_grasp_lift, achieved + args.lift_step)
        target_xyz = [grasp_xyz[0], grasp_xyz[1], grasp_xyz[2] + next_height]
        try:
            result = solve_grasp_axis(
                node,
                target_xyz,
                results[-1].arm_pos if results else grasp_result.arm_pos,
                retract_arm_pos,
                args,
                f"抓取后分步抬高到{next_height * 100:.0f}cm",
                side=side,
                cancel_requested=cancel_requested,
            )
        except GraspCancelled:
            raise
        except RuntimeError:
            if achieved + 1e-9 < args.min_post_grasp_lift:
                raise
            node.node.get_logger().warning(
                f"期望抬高未完全可解，降级到 {achieved * 100:.0f}cm"
            )
            break
        results.append(result)
        achieved = next_height
    if not results:
        raise RuntimeError("抓取后没有生成任何抬高 IK 结果")
    return results, achieved


def solve_cartesian_segment(
    node,
    start_xyz,
    target_xyz,
    start_result,
    retract_arm_pos,
    args,
    description,
    cancel_requested=lambda: False,
    side=ArmSide.RIGHT,
    level_hand=False,
):
    start = np.asarray(start_xyz, dtype=float)
    target = np.asarray(target_xyz, dtype=float)
    distance = float(np.linalg.norm(target - start))
    steps = max(1, int(math.ceil(distance / args.cartesian_step)))
    results = []
    seed = start_result.arm_pos
    for step in range(1, steps + 1):
        _check_canceled(cancel_requested)
        waypoint = (start + step / steps * (target - start)).tolist()
        result = solve_grasp_axis(
            node,
            waypoint,
            seed,
            retract_arm_pos,
            args,
            f"{description} {step}/{steps}",
            side=side,
            cancel_requested=cancel_requested,
            level_hand=level_hand,
        )
        results.append(result)
        seed = result.arm_pos
    return results


def solve_high_retract_segment(
    node,
    start_xyz,
    target_xyz,
    start_result,
    retract_arm_pos,
    args,
    description,
    cancel_requested=lambda: False,
    side=ArmSide.RIGHT,
):
    start = np.asarray(start_xyz, dtype=float)
    target = np.asarray(target_xyz, dtype=float)
    distance = float(np.linalg.norm(target - start))
    steps = max(1, int(math.ceil(distance / args.cartesian_step)))
    results = []
    seed = start_result.arm_pos
    for step in range(1, steps + 1):
        _check_canceled(cancel_requested)
        waypoint = (start + step / steps * (target - start)).tolist()
        try:
            result = solve_grasp_axis(
                node,
                waypoint,
                seed,
                retract_arm_pos,
                args,
                f"{description} {step}/{steps}",
                side=side,
                approximate_position_tolerance=(
                    args.high_retract_position_tolerance
                ),
                approximate_axis_tolerance=args.high_retract_axis_tolerance,
                cancel_requested=cancel_requested,
            )
        except GraspCancelled:
            raise
        except RuntimeError as error:
            node.node.get_logger().warning(f"高位后撤提前停止：{error}")
            break
        results.append(result)
        seed = result.arm_pos
    return results


def _arm_slice(side):
    return slice(0, 7) if side == ArmSide.LEFT else slice(7, 14)


def _plan_joint_travel(plan, current_arm_pos):
    states = [
        current_arm_pos,
        plan.retract_arm_pos,
        plan.pre_grasp.arm_pos,
        *(result.arm_pos for result in plan.approach_steps),
        *(result.arm_pos for result in plan.lift_steps),
        *(result.arm_pos for result in plan.high_retract_steps),
        *(result.arm_pos for _stage, results in plan.return_segments for result in results),
        current_arm_pos,
    ]
    active = _arm_slice(plan.side)
    return sum(
        float(
            np.linalg.norm(
                np.asarray(after[active], dtype=float)
                - np.asarray(before[active], dtype=float)
            )
        )
        for before, after in zip(states, states[1:])
    )


def _plan_grasp_for_side(
    node,
    current_arm_pos,
    target_xyz,
    args,
    source,
    side,
    cancel_requested=lambda: False,
    feedback=lambda _stage, _detail="": None,
):
    feedback("planning", "solving staged grasp IK")
    node.node.get_logger().info(f"抓取规划输入：target_xyz={target_xyz} "
        f"initial_joints={list(current_arm_pos)} side={side.value} "
        f"plane_z={args.grasp_plane_z} lift={args.post_grasp_lift}")
    _check_canceled(cancel_requested)
    depth_offset = args.tag_depth if source == "apriltag" else 0.0
    object_center_x = target_xyz[0] + depth_offset
    grasp_xyz = [
        object_center_x - args.gripper_reach + args.grasp_x_offset,
        target_xyz[1],
        args.grasp_plane_z,
    ]
    source_label = SOURCE_LABELS[source]
    check_reachable(grasp_xyz, target_xyz, args, source_label, side)

    current_xyz = node.solver.fk_xyz(side, current_arm_pos)
    retract_xyz = [
        current_xyz[0] - args.backward,
        current_xyz[1],
        current_xyz[2] + args.initial_upward,
    ]
    retract_result = solve_grasp_axis(
        node,
        retract_xyz,
        current_arm_pos,
        current_arm_pos,
        args,
        "准备段后撤抬高",
        side=side,
        # Clearance retract keeps the current wrist; leveling bias is for grasp.
        apply_wrist_bias=False,
        # Field postures often land ~0.2 mm over the strict IK eps.
        approximate_position_tolerance=0.001,
        approximate_axis_tolerance=args.grasp_axis_orientation_eps,
        cancel_requested=cancel_requested,
    )
    retract_arm_pos = retract_result.arm_pos
    standoff = args.standoff
    min_pre_x = GRASP_X_REACHABLE[0]
    if grasp_xyz[0] - standoff < min_pre_x - 1e-6:
        standoff = max(0.0, grasp_xyz[0] - min_pre_x)
        if standoff < 0.01:
            raise RuntimeError("抓取点太靠近躯干，无法保留安全接近距离")
    pre_grasp_clearance = float(getattr(args, "pre_grasp_clearance", 0.0) or 0.0)
    pre_grasp_xyz = [
        grasp_xyz[0] - standoff,
        grasp_xyz[1],
        args.grasp_plane_z + pre_grasp_clearance,
    ]
    pre_grasp_result = solve_grasp_axis(
        node,
        pre_grasp_xyz,
        retract_arm_pos,
        retract_arm_pos,
        args,
        "预抓取点",
        side=side,
        cancel_requested=cancel_requested,
        level_hand=True,
    )
    approach_results = solve_cartesian_segment(
        node,
        pre_grasp_xyz,
        grasp_xyz,
        pre_grasp_result,
        retract_arm_pos,
        args,
        "水平接近",
        cancel_requested,
        side,
        level_hand=True,
    )
    grasp_result = approach_results[-1]
    lift_results, achieved_lift = solve_lift_steps(
        node,
        grasp_xyz,
        grasp_result,
        retract_arm_pos,
        args,
        cancel_requested,
        side,
    )
    post_grasp_xyz = [
        grasp_xyz[0],
        grasp_xyz[1],
        args.grasp_plane_z + achieved_lift,
    ]
    retract_distance = float(getattr(args, "post_grasp_retract", args.standoff))
    high_retract_target = [
        max(GRASP_X_REACHABLE[0], grasp_xyz[0] - retract_distance),
        grasp_xyz[1],
        post_grasp_xyz[2],
    ]
    high_retract_results = solve_high_retract_segment(
        node,
        post_grasp_xyz,
        high_retract_target,
        lift_results[-1],
        retract_arm_pos,
        args,
        "高位后撤",
        cancel_requested,
        side,
    )
    def solve_return_waypoint(target, seed):
        return solve_holding_waypoint(node, target, seed, retract_arm_pos, args,
                                      side, cancel_requested)

    holding = getattr(args, "hold_after_grasp", False)
    # Try complete return paths from progressively shorter, already solved
    # retract prefixes. No physical motion occurs while comparing candidates.
    counts = range(len(high_retract_results), -1, -1) if holding else [len(high_retract_results)]
    failures = []
    for count in counts:
        _check_canceled(cancel_requested)
        retract_end = high_retract_results[count-1] if count else lift_results[-1]
        retract_end_xyz = list(node.solver.fk_xyz(side, retract_end.arm_pos))
        place_clearance = float(getattr(args, "place_clearance", 0.0))
        place_xyz = [retract_end_xyz[0], retract_end_xyz[1], args.grasp_plane_z + place_clearance]
        place_steps = []
        if not holding and place_xyz[2] + 1e-6 < retract_end_xyz[2]:
            place_steps = solve_cartesian_segment(
                node, retract_end_xyz, place_xyz, retract_end, retract_arm_pos,
                args, "放下", cancel_requested, side,
            )
        return_start = place_steps[-1] if place_steps else retract_end
        try:
            return_segments = plan_holding_return(
                node, return_start, list(current_arm_pos), retract_arm_pos,
                args, side, cancel_requested, solve_waypoint=solve_return_waypoint,
                relax_lift_clearance=bool(place_steps),
            )
        except GraspCancelled:
            raise
        except RuntimeError as error:
            if not holding:
                raise
            failures.append(f"retract_steps={count} xyz={retract_end_xyz}: {error}")
            node.node.get_logger().warning('持物回位候选失败：'+failures[-1])
            continue
        node.node.get_logger().info(f'持物回位路径已选定：retract_steps={count}/'
            f'{len(high_retract_results)} actual_xyz={retract_end_xyz}')
        high_retract_results = high_retract_results[:count]
        break
    else:
        raise RuntimeError('持物回位全部候选规划失败；'+' | '.join(failures))
    return SimpleNamespace(
        side=side,
        retract=retract_result,
        retract_arm_pos=retract_arm_pos,
        pre_grasp=pre_grasp_result,
        approach_steps=approach_results,
        grasp=grasp_result,
        lift_steps=lift_results,
        post_grasp=lift_results[-1],
        high_retract_steps=high_retract_results,
        place_steps=place_steps,
        return_segments=return_segments,
        achieved_lift=achieved_lift,
    )


def plan_grasp(
    node,
    current_arm_pos,
    target_xyz,
    args,
    source,
    cancel_requested=lambda: False,
    feedback=lambda _stage, _detail="": None,
):
    requested_side = getattr(args, "arm_side", "auto")
    if requested_side != "auto":
        return _plan_grasp_for_side(
            node,
            current_arm_pos,
            target_xyz,
            args,
            source,
            ArmSide(requested_side),
            cancel_requested,
            feedback,
        )

    plans = []
    failures = []
    preferred = (
        (ArmSide.LEFT, ArmSide.RIGHT)
        if target_xyz[1] >= 0.0
        else (ArmSide.RIGHT, ArmSide.LEFT)
    )
    for side in preferred:
        _check_canceled(cancel_requested)
        feedback("planning", f"evaluating {side.value} arm")
        try:
            plan = _plan_grasp_for_side(
                node,
                current_arm_pos,
                target_xyz,
                args,
                source,
                side,
                cancel_requested,
                feedback,
            )
        except GraspCancelled:
            raise
        except RuntimeError as error:
            failures.append(f"{side.value}: {error}")
            node.node.get_logger().warning(
                f"{side.value} arm grasp plan rejected: {error}"
            )
            continue
        plan.selection_cost = _plan_joint_travel(plan, current_arm_pos)
        plans.append(plan)

    if not plans:
        raise RuntimeError("左右臂均无法完成抓取规划：" + "；".join(failures))
    selected = min(plans, key=lambda plan: plan.selection_cost)
    node.node.get_logger().info(
        f"selected {selected.side.value} arm; "
        f"joint_travel={selected.selection_cost:.3f}"
    )
    feedback(
        "planning",
        f"selected {selected.side.value} arm "
        f"(joint travel {selected.selection_cost:.3f} rad)",
    )
    return selected


def grip_close_position_for(args, target):
    catalog = getattr(args, "target_catalog", None)
    if catalog is not None:
        return catalog.spec(target).grip_close_position
    return getattr(args, f"{target}_grip_close_position")
