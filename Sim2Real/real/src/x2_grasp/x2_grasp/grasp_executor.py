"""Execute an already validated grasp plan on X2 hardware."""

from __future__ import annotations

from types import SimpleNamespace
import threading
import time

from x2_common import RetryExhaustedError, run_with_retry

from .grasp_errors import GraspCancelled
from .grasp_planner import grip_close_position_for


def make_hardware_args(args):
    return SimpleNamespace(
        urdf=None,
        side="right",
        target=None,
        target_6d=None,
        target_rpy=None,
        keep_current_rpy=False,
        orientation_weight=1.0,
        orientation_eps=1e-3,
        dry_run=not args.execute,
        duration=args.duration,
        command_topic="/mc/upper_body_command",
        joint_state_service="/aimdk_5Fmsgs/srv/GetAllJointState",
        action_service="/aimdk_5Fmsgs/srv/SetMcAction",
        source="x2_arm",
        frame_id="mc_upper_body",
        hand_command_topic="/aima/hal/joint/hand/command",
        hand_publish_hz=50.0,
        ik_backend=getattr(args, "ik_backend", "auto"),
        command_backend=getattr(args, "command_backend", "auto"),
    )


def request_action_with_retry(
    node, action_desc, attempts=3, cancel_requested=lambda: False
):
    stop_requested = threading.Event()

    def request(attempt):
        if cancel_requested():
            stop_requested.set()
            raise RuntimeError("grasp goal canceled")
        node.node.get_logger().info(
            f"请求模式 {action_desc}（第 {attempt}/{attempts} 次）"
        )
        node.switch_action(action_desc)
        # Short settle after mode accept; keep long enough for MC to apply.
        deadline = time.monotonic() + 0.4
        while time.monotonic() < deadline:
            if cancel_requested():
                stop_requested.set()
                raise RuntimeError("grasp goal canceled")
            time.sleep(min(0.05, deadline - time.monotonic()))

    try:
        run_with_retry(
            request,
            stop_requested,
            max_attempts=attempts,
            initial_delay_seconds=0.25,
            max_delay_seconds=0.5,
        )
    except RetryExhaustedError as error:
        raise RuntimeError(
            f"模式请求最终失败：{action_desc}: {error.__cause__}"
        ) from error
    if stop_requested.is_set() or cancel_requested():
        raise GraspCancelled("grasp goal canceled while switching control mode")


def _check_canceled(cancel_requested) -> None:
    if cancel_requested():
        raise GraspCancelled("grasp goal canceled during hardware execution")


def _publish_trajectory(node, start, goal, duration, cancel_requested) -> None:
    _check_canceled(cancel_requested)
    try:
        node.publish_trajectory(
            start,
            goal,
            duration,
            cancel_requested=cancel_requested,
        )
    except InterruptedError as error:
        raise GraspCancelled(str(error)) from error


def _command_gripper(command, cancel_requested, *args, **kwargs):
    _check_canceled(cancel_requested)
    try:
        return command(*args, cancel_requested=cancel_requested, **kwargs)
    except InterruptedError as error:
        raise GraspCancelled(str(error)) from error


def _segment_duration(budget: float, count: int) -> float:
    """Pace multi-step legs by budget; don't burn the whole budget on a 1-step leg."""
    if count < 1:
        raise ValueError("segment count must be positive")
    if count == 1:
        return min(budget, max(0.4, 0.45 * budget))
    return budget / count


def execute_grasp(
    node,
    current_arm_pos,
    plan,
    args,
    target,
    cancel_requested=lambda: False,
    feedback=lambda _stage, _detail="": None,
):
    _check_canceled(cancel_requested)
    if getattr(args, "hold_after_grasp", False) and getattr(plan, "place_steps", None):
        raise RuntimeError("holding grasp cannot contain a place/release segment")
    if not plan.return_segments or not plan.return_segments[-1][1]:
        raise RuntimeError("holding return plan must end at the initial joint posture")
    # Return plans may end at the clipped home when the measured posture sits
    # slightly past model limits (see holding_return._clip_measured_home).
    home_arm_pos = list(node.solver.clip_arm_pos(list(current_arm_pos)))
    if list(plan.return_segments[-1][1][-1].arm_pos) != home_arm_pos:
        raise RuntimeError("holding return plan must end at the initial joint posture")
    grip_position = grip_close_position_for(args, target)
    side = plan.side.value

    # Command publisher allows only one stream at a time (arm or hand). Keep
    # gripper and arm sequential; overlap here causes "generator already executing".
    feedback("preparing", "closing gripper and moving to clearance pose")
    _command_gripper(
        node.close_gripper,
        cancel_requested,
        side,
        seconds=args.initial_close_seconds,
    )
    _publish_trajectory(
        node,
        current_arm_pos,
        plan.retract_arm_pos,
        args.duration,
        cancel_requested,
    )

    feedback("approaching", "opening gripper and moving to pre-grasp pose")
    _command_gripper(
        node.open_gripper,
        cancel_requested,
        side,
        seconds=args.open_seconds,
    )
    _publish_trajectory(
        node,
        plan.retract_arm_pos,
        plan.pre_grasp.arm_pos,
        args.duration,
        cancel_requested,
    )

    approach_start = plan.pre_grasp.arm_pos
    approach_duration = _segment_duration(
        args.approach_duration, len(plan.approach_steps)
    )
    for index, approach_result in enumerate(plan.approach_steps, 1):
        feedback("approaching", f"cartesian step {index}/{len(plan.approach_steps)}")
        _publish_trajectory(
            node,
            approach_start,
            approach_result.arm_pos,
            approach_duration,
            cancel_requested,
        )
        approach_start = approach_result.arm_pos

    settle = float(getattr(args, "approach_settle_seconds", 0.0) or 0.0)
    if settle > 0.0:
        feedback("approaching", "settling at grasp pose before close")
        deadline = time.monotonic() + settle
        while time.monotonic() < deadline:
            _check_canceled(cancel_requested)
            time.sleep(min(0.05, max(0.0, deadline - time.monotonic())))

    feedback("gripping", f"setting {side} gripper to {grip_position:.3f}")
    _command_gripper(
        node.set_gripper_position,
        cancel_requested,
        side,
        grip_position,
        seconds=args.grip_close_seconds,
    )

    post_budget = float(getattr(args, "post_grasp_duration", args.duration))
    lift_start = plan.grasp.arm_pos
    lift_duration = post_budget * args.lift_step / max(
        plan.achieved_lift, args.lift_step
    )
    for index, lift_result in enumerate(plan.lift_steps, 1):
        feedback("lifting", f"lift step {index}/{len(plan.lift_steps)}")
        _publish_trajectory(
            node,
            lift_start,
            lift_result.arm_pos,
            lift_duration,
            cancel_requested,
        )
        lift_start = lift_result.arm_pos

    high_retract_start = plan.post_grasp.arm_pos
    if plan.high_retract_steps:
        retract_duration = _segment_duration(
            post_budget, len(plan.high_retract_steps)
        )
        for index, result in enumerate(plan.high_retract_steps, 1):
            feedback(
                "retracting",
                f"high retract step {index}/{len(plan.high_retract_steps)}",
            )
            _publish_trajectory(
                node,
                high_retract_start,
                result.arm_pos,
                retract_duration,
                cancel_requested,
            )
            high_retract_start = result.arm_pos

    place_start = high_retract_start
    place_steps = getattr(plan, "place_steps", None) or []
    if place_steps:
        place_duration = _segment_duration(post_budget, len(place_steps))
        for index, result in enumerate(place_steps, 1):
            feedback("placing", f"place lower step {index}/{len(place_steps)}")
            _publish_trajectory(
                node,
                place_start,
                result.arm_pos,
                place_duration,
                cancel_requested,
            )
            place_start = result.arm_pos
        feedback("placing", "opening gripper to release object")
        _command_gripper(
            node.open_gripper,
            cancel_requested,
            side,
            seconds=args.open_seconds,
        )

    # Both joint-return segments, including the final home leg, were validated
    # before any hardware motion. Do not append an unchecked final move.
    return_start = place_start
    for stage, results in plan.return_segments:
        segment_duration = _segment_duration(args.duration, len(results))
        for index, result in enumerate(results, 1):
            feedback(stage, f"return step {index}/{len(results)}")
            _publish_trajectory(
                node, return_start, result.arm_pos,
                segment_duration, cancel_requested,
            )
            return_start = result.arm_pos
    feedback("completed", "grasp, place, and return completed")
