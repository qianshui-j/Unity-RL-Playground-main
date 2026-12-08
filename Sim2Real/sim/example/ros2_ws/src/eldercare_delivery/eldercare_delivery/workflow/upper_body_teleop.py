#!/usr/bin/env python3

"""Keyboard and scriptable upper-body teleop for the X2 14-DoF arms and grippers.

Controls the Unity AimDK upper-body interfaces directly without modifying x2_grasp:
- /aimdk_5Fmsgs/srv/SetMcAction (STAND_DEFAULT -> UPPERBODY_REMOTE_SPLIT)
- /mc/upper_body_command (14 arm joints + hand_sub_mode=1)
- /aima/hal/joint/hand/command (direct claw open/close 0..1)
- /aima/hal/joint/arm/state and /aima/hal/joint/hand/state (feedback)
- /clock (use_sim_time=true so command headers stay within the 200 ms window)
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
import select
import signal
import sys
import termios
import time
import tty
from typing import Callable

from aimdk_msgs.msg import (
    HandCommand,
    HandCommandArray,
    HandStateArray,
    HandType,
    JointStateArray,
    UpperBodyCommandArray,
)
from aimdk_msgs.srv import GetAllJointState, SetMcAction
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from x2_arm.config import ARM_POS_ORDER, ArmSide, X2IKConfig
from x2_arm.native_solver import create_ik_solver
from x2_arm.trajectory import interpolate_arm_pos

from ..runtime.joint_feedback import (
    HAND_STATE_TOPIC,
    JOINT_STATE_TOPICS,
    hand_openings,
    validate_joint_group,
)
from .delivery import INITIAL


UPPER_BODY_COMMAND_TOPIC = '/mc/upper_body_command'
HAND_COMMAND_TOPIC = '/aima/hal/joint/hand/command'
SET_MC_ACTION_SERVICE = '/aimdk_5Fmsgs/srv/SetMcAction'
GET_ALL_JOINT_STATE_SERVICE = '/aimdk_5Fmsgs/srv/GetAllJointState'
DEFAULT_SOURCE = 'sdk_upper_body_teleop'

# Matches AimdkArmHandController.JointLimits (left 7 + right 7, radians).
ARM_JOINT_LIMITS: tuple[tuple[float, float], ...] = (
    (-3.08, 2.04),
    (-0.061, 2.993),
    (-2.556, 2.556),
    (-2.3556, 0.0),
    (-2.556, 2.556),
    (-0.558, 0.558),
    (-1.571, 0.724),
    (-3.08, 2.04),
    (-2.993, 0.061),
    (-2.556, 2.556),
    (-2.3556, 0.0),
    (-2.556, 2.556),
    (-0.558, 0.558),
    (-0.724, 1.571),
)

JOINT_SHORT_LABELS: tuple[str, ...] = (
    'shoulder_pitch',
    'shoulder_roll',
    'shoulder_yaw',
    'elbow',
    'wrist_yaw',
    'wrist_pitch',
    'wrist_roll',
)

HELP = """
X2 Upper-Body 14-DoF & Gripper Teleop (keep this terminal focused)

  Mode & Arm Selection
    Tab     : toggle active arm (right / left)
    P       : toggle control mode (cartesian IK / joint)
    1 - 7   : select joint 1..7 on active arm (in joint mode)

  Joint Mode (active arm, selected joint)
    ] / +   : increase joint angle (+joint_step rad)
    [ / -   : decrease joint angle (-joint_step rad)

  Cartesian IK Mode (active arm EE in robot base frame, keeps current RPY)
    I / K   : +X / -X (forward / backward)
    J / L   : +Y / -Y (left / right)
    U / O   : +Z / -Z (up / down)

  Gripper (0.0 closed .. 1.0 open)
    G       : toggle active gripper open (1.0) / close (0.10)
    C / V   : close (-hand_step) / open (+hand_step) active gripper
    B       : open both grippers (1.0)

  Presets & Safety
    H       : move smoothly to ready pre-grasp pose
    R       : move smoothly to folded INITIAL pose
    M       : toggle MC mode (UPPERBODY_REMOTE_SPLIT / STAND_DEFAULT)
    Space/0 : sync target to measured pose and hold
    S       : print live 14-joint, EE pose, and gripper telemetry
    Esc     : stop cleanly and exit
"""


def clamp_arm_positions(
    arm_pos: list[float] | tuple[float, ...],
    limits: tuple[tuple[float, float], ...] = ARM_JOINT_LIMITS,
) -> list[float]:
    if len(arm_pos) != len(ARM_POS_ORDER):
        raise ValueError(f'expected {len(ARM_POS_ORDER)} arm joints, got {len(arm_pos)}')
    clamped = []
    for value, (low, high) in zip(arm_pos, limits):
        val = float(value)
        if not math.isfinite(val):
            raise ValueError(f'non-finite joint angle: {value}')
        clamped.append(min(high, max(low, val)))
    return clamped


def clamp_hand_position(value: float) -> float:
    val = float(value)
    if not math.isfinite(val):
        raise ValueError(f'non-finite gripper position: {value}')
    return min(1.0, max(0.0, val))


def arm_positions_from_joint_array(message: JointStateArray) -> list[float]:
    validate_joint_group('arm_joints', message)
    by_name = {state.name: float(state.position) for state in message.joints}
    return [by_name[name] for name in ARM_POS_ORDER]


@dataclass
class TeleopAction:
    kind: str
    detail: str
    target_arm: list[float] | None = None
    target_hands: tuple[float, float] | None = None
    duration: float = 0.0
    hand_only: bool = False
    mc_mode: str | None = None
    should_exit: bool = False


class UpperBodyTeleopState:
    """Pure state machine for 14-joint and Cartesian IK upper-body teleop."""

    def __init__(
        self,
        arm_pos: list[float],
        hand_pos: tuple[float, float] = (1.0, 1.0),
        *,
        solver=None,
        joint_step: float = 0.05,
        cartesian_step: float = 0.02,
        hand_step: float = 0.10,
        close_target: float = 0.10,
        active_side: str = 'right',
        mode: str = 'cartesian',
        ready_pose: list[float] | None = None,
    ) -> None:
        if active_side not in ('left', 'right'):
            raise ValueError(f'invalid active_side: {active_side}')
        if mode not in ('cartesian', 'joint'):
            raise ValueError(f'invalid mode: {mode}')
        self.arm_pos = clamp_arm_positions(arm_pos)
        self.hand_pos = [clamp_hand_position(hand_pos[0]), clamp_hand_position(hand_pos[1])]
        self.solver = solver
        self.joint_step = max(0.005, float(joint_step))
        self.cartesian_step = max(0.002, float(cartesian_step))
        self.hand_step = max(0.01, float(hand_step))
        self.close_target = clamp_hand_position(close_target)
        self.active_side = active_side
        self.mode = mode if solver is not None else 'joint'
        self.selected_joint = 0
        self.mc_mode = 'UPPERBODY_REMOTE_SPLIT'
        self.ready_pose = (
            clamp_arm_positions(ready_pose)
            if ready_pose is not None
            else self._compute_ready_pose()
        )

    def _compute_ready_pose(self) -> list[float]:
        if self.solver is not None and hasattr(self.solver, 'solve_axis'):
            seed = clamp_arm_positions(INITIAL)
            side = ArmSide(self.active_side)
            y_pos = -0.24 if side == ArmSide.RIGHT else 0.24
            solved = self.solver.solve_axis(
                side=side,
                target_xyz=[0.22, y_pos, 0.17],
                target_axis=[1.0, 0.0, 0.0],
                current_arm_pos=seed,
                orientation_weight=1.0,
                orientation_eps=0.05,
            )
            if solved.success:
                return clamp_arm_positions(solved.arm_pos)
        return clamp_arm_positions(
            self.solver.ready_arm_pos()
            if self.solver is not None
            else X2IKConfig.default_omnipicker().ready_arm_pos()
        )

    @property
    def side_index(self) -> int:
        return 0 if self.active_side == 'left' else 1

    @property
    def selected_global_joint(self) -> int:
        return self.side_index * 7 + self.selected_joint

    def sync_measured(
        self, arm_pos: list[float], hand_pos: tuple[float, float] | None = None
    ) -> None:
        self.arm_pos = clamp_arm_positions(arm_pos)
        if hand_pos is not None:
            self.hand_pos = [clamp_hand_position(hand_pos[0]), clamp_hand_position(hand_pos[1])]

    def step_joint(self, global_index: int, delta: float) -> TeleopAction:
        if not 0 <= global_index < len(ARM_POS_ORDER):
            raise IndexError(f'joint index out of range: {global_index}')
        updated = list(self.arm_pos)
        low, high = ARM_JOINT_LIMITS[global_index]
        updated[global_index] = min(high, max(low, updated[global_index] + float(delta)))
        self.arm_pos = updated
        name = ARM_POS_ORDER[global_index]
        return TeleopAction(
            kind='arm',
            detail=f'{name} -> {updated[global_index]:+.3f} rad',
            target_arm=list(self.arm_pos),
            target_hands=(self.hand_pos[0], self.hand_pos[1]),
            duration=0.12,
        )

    def step_cartesian(self, dx: float, dy: float, dz: float) -> TeleopAction:
        if self.solver is None:
            return TeleopAction(kind='noop', detail='IK solver unavailable; switch to joint mode')
        side = ArmSide(self.active_side)
        cur_xyz = self.solver.fk_xyz(side, self.arm_pos)
        cur_rpy = self.solver.fk_rpy(side, self.arm_pos)
        target_xyz = [cur_xyz[0] + dx, cur_xyz[1] + dy, cur_xyz[2] + dz]
        result = self.solver.solve_pose(
            side,
            target_xyz,
            cur_rpy,
            current_arm_pos=self.arm_pos,
            orientation_weight=0.8,
            orientation_eps=0.05,
        )
        if not result.success:
            result = self.solver.solve_position(side, target_xyz, current_arm_pos=self.arm_pos)
        if not result.success:
            return TeleopAction(
                kind='rejected',
                detail=(
                    f'{self.active_side} IK failed for '
                    f'[{target_xyz[0]:.3f}, {target_xyz[1]:.3f}, {target_xyz[2]:.3f}] '
                    f'(err={result.error_norm:.4f})'
                ),
            )
        self.arm_pos = clamp_arm_positions(result.arm_pos)
        return TeleopAction(
            kind='arm',
            detail=(
                f'{self.active_side} EE -> '
                f'[{result.final_xyz[0]:.3f}, {result.final_xyz[1]:.3f}, {result.final_xyz[2]:.3f}]'
            ),
            target_arm=list(self.arm_pos),
            target_hands=(self.hand_pos[0], self.hand_pos[1]),
            duration=0.18,
        )

    def set_gripper(self, side: str, position: float) -> TeleopAction:
        clamped = clamp_hand_position(position)
        if side == 'left':
            self.hand_pos[0] = clamped
        elif side == 'right':
            self.hand_pos[1] = clamped
        elif side == 'both':
            self.hand_pos = [clamped, clamped]
        else:
            raise ValueError(f'invalid gripper side: {side}')
        return TeleopAction(
            kind='hand',
            detail=(
                f'gripper[{side}] -> {clamped:.2f} '
                f'(L={self.hand_pos[0]:.2f}, R={self.hand_pos[1]:.2f})'
            ),
            target_arm=list(self.arm_pos),
            target_hands=(self.hand_pos[0], self.hand_pos[1]),
            duration=0.4,
            hand_only=True,
        )

    def handle_key(self, key: str) -> TeleopAction:
        if key in {'\x1b', '\x03'}:
            return TeleopAction(kind='exit', detail='exit requested', should_exit=True)
        if key == '\t':
            self.active_side = 'left' if self.active_side == 'right' else 'right'
            return TeleopAction(kind='info', detail=f'active arm -> {self.active_side}')

        lower = key.lower()
        if lower == 'p':
            if self.mode == 'joint' and self.solver is None:
                return TeleopAction(
                    kind='info', detail='IK solver unavailable; staying in joint mode'
                )
            self.mode = 'joint' if self.mode == 'cartesian' else 'cartesian'
            return TeleopAction(kind='info', detail=f'control mode -> {self.mode}')

        if lower in {'1', '2', '3', '4', '5', '6', '7'}:
            self.selected_joint = int(lower) - 1
            return TeleopAction(
                kind='info',
                detail=(
                    f'selected joint {self.selected_joint + 1}: '
                    f'{ARM_POS_ORDER[self.selected_global_joint]}'
                ),
            )

        if key in {']', '+', '='}:
            return self.step_joint(self.selected_global_joint, +self.joint_step)
        if key in {'[', '-', '_'}:
            return self.step_joint(self.selected_global_joint, -self.joint_step)

        cartesian_deltas = {
            'i': (+self.cartesian_step, 0.0, 0.0),
            'k': (-self.cartesian_step, 0.0, 0.0),
            'j': (0.0, +self.cartesian_step, 0.0),
            'l': (0.0, -self.cartesian_step, 0.0),
            'u': (0.0, 0.0, +self.cartesian_step),
            'o': (0.0, 0.0, -self.cartesian_step),
        }
        if lower in cartesian_deltas:
            if self.mode == 'cartesian':
                return self.step_cartesian(*cartesian_deltas[lower])
            if lower == 'j':
                return self.step_joint(self.selected_global_joint, -self.joint_step)
            if lower == 'l':
                return self.step_joint(self.selected_global_joint, +self.joint_step)
            return TeleopAction(
                kind='noop',
                detail=(
                    'in joint mode; use [ / ] (or J / L) for joints, '
                    'or press P for cartesian mode'
                ),
            )

        if lower == 'g':
            current = self.hand_pos[self.side_index]
            target = self.close_target if current > 0.5 else 1.0
            return self.set_gripper(self.active_side, target)
        if lower == 'c':
            return self.set_gripper(
                self.active_side, self.hand_pos[self.side_index] - self.hand_step
            )
        if lower == 'v':
            return self.set_gripper(
                self.active_side, self.hand_pos[self.side_index] + self.hand_step
            )
        if lower == 'b':
            return self.set_gripper('both', 1.0)

        if lower == 'r':
            self.arm_pos = clamp_arm_positions(INITIAL)
            return TeleopAction(
                kind='arm',
                detail='preset -> folded INITIAL pose',
                target_arm=list(self.arm_pos),
                target_hands=(self.hand_pos[0], self.hand_pos[1]),
                duration=2.0,
            )
        if lower == 'h':
            self.arm_pos = self._compute_ready_pose()
            return TeleopAction(
                kind='arm',
                detail=f'preset -> {self.active_side} horizontal pre-grasp pose',
                target_arm=list(self.arm_pos),
                target_hands=(self.hand_pos[0], self.hand_pos[1]),
                duration=2.0,
            )
        if lower == 'm':
            next_mode = (
                'STAND_DEFAULT'
                if self.mc_mode == 'UPPERBODY_REMOTE_SPLIT'
                else 'UPPERBODY_REMOTE_SPLIT'
            )
            self.mc_mode = next_mode
            return TeleopAction(kind='mode', detail=f'MC mode -> {next_mode}', mc_mode=next_mode)
        if lower in {' ', '0'}:
            return TeleopAction(kind='hold', detail='syncing and holding measured pose')
        if lower == 's':
            return TeleopAction(kind='status', detail='telemetry requested')

        return TeleopAction(kind='noop', detail=f'unmapped key: {key!r}')


class UpperBodyTeleopNode(Node):
    """ROS 2 node bridging UpperBodyTeleopState to Unity AimDK topics/services."""

    def __init__(
        self,
        *,
        use_sim_time: bool = True,
        source: str = DEFAULT_SOURCE,
        publish_hz: float = 50.0,
        ik_backend: str = 'auto',
    ) -> None:
        super().__init__(
            'upper_body_teleop',
            parameter_overrides=[Parameter('use_sim_time', value=bool(use_sim_time))],
        )
        self.source = source
        self.publish_hz = max(10.0, float(publish_hz))
        self.sequence = 0
        self.latest_arm_pos: list[float] | None = None
        self.latest_hand_pos: tuple[float, float] | None = None
        self.last_arm_rx = 0.0
        self.last_hand_rx = 0.0

        self.solver = None
        try:
            self.solver = create_ik_solver(X2IKConfig.default_omnipicker(), backend=ik_backend)
        except Exception as error:  # pragma: no cover - fallback when native/pinocchio absent
            self.get_logger().warning(f'IK solver unavailable ({error}); joint mode only')

        command_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        feedback_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.upper_pub = self.create_publisher(
            UpperBodyCommandArray, UPPER_BODY_COMMAND_TOPIC, command_qos
        )
        self.hand_pub = self.create_publisher(HandCommandArray, HAND_COMMAND_TOPIC, command_qos)
        self.create_subscription(
            JointStateArray, JOINT_STATE_TOPICS['arm_joints'], self._on_arm_state, feedback_qos
        )
        self.create_subscription(
            HandStateArray, HAND_STATE_TOPIC, self._on_hand_state, feedback_qos
        )
        self.action_client = self.create_client(SetMcAction, SET_MC_ACTION_SERVICE)
        self.joint_client = self.create_client(GetAllJointState, GET_ALL_JOINT_STATE_SERVICE)

    def _on_arm_state(self, message: JointStateArray) -> None:
        try:
            self.latest_arm_pos = arm_positions_from_joint_array(message)
            self.last_arm_rx = time.monotonic()
        except ValueError:
            pass

    def _on_hand_state(self, message: HandStateArray) -> None:
        try:
            openings = hand_openings(message)
            self.latest_hand_pos = (float(openings[0]), float(openings[1]))
            self.last_hand_rx = time.monotonic()
        except ValueError:
            pass

    def wait_for_clock(self, timeout_sec: float = 5.0) -> bool:
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.get_clock().now().nanoseconds > 0:
                return True
        return self.get_clock().now().nanoseconds > 0

    def wait_for_initial_state(
        self, timeout_sec: float = 5.0
    ) -> tuple[list[float], tuple[float, float]]:
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.latest_arm_pos is not None and self.latest_hand_pos is not None:
                return list(self.latest_arm_pos), tuple(self.latest_hand_pos)
        if self.latest_arm_pos is None and self.joint_client.wait_for_service(timeout_sec=1.0):
            future = self.joint_client.call_async(GetAllJointState.Request())
            rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
            response = future.result()
            if response is not None and len(response.arm_joints) == len(ARM_POS_ORDER):
                by_name = {joint.name: float(joint.position) for joint in response.arm_joints}
                if all(name in by_name for name in ARM_POS_ORDER):
                    self.latest_arm_pos = [by_name[name] for name in ARM_POS_ORDER]
        if self.latest_arm_pos is None:
            raise RuntimeError(
                'timed out waiting for fresh /aima/hal/joint/arm/state feedback from Unity'
            )
        hand = self.latest_hand_pos if self.latest_hand_pos is not None else (1.0, 1.0)
        return list(self.latest_arm_pos), hand

    def set_mc_mode(self, action_desc: str, timeout_sec: float = 5.0) -> None:
        if not self.action_client.wait_for_service(timeout_sec=timeout_sec):
            raise RuntimeError(f'{SET_MC_ACTION_SERVICE} service unavailable')
        request = SetMcAction.Request()
        request.source = self.source
        request.command.action_desc = action_desc
        future = self.action_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_sec)
        result = future.result()
        if result is None:
            raise RuntimeError(f'SetMcAction({action_desc}) timed out')
        if result.response.status.value != 1:
            raise RuntimeError(f'SetMcAction({action_desc}) rejected: {result.response.message}')

    def prepare_upper_body_mode(self) -> None:
        # control.md: transition via STAND_DEFAULT before entering UPPERBODY_REMOTE_SPLIT.
        self.set_mc_mode('STAND_DEFAULT')
        self.set_mc_mode('UPPERBODY_REMOTE_SPLIT')

    def build_upper_body_msg(
        self, arm_pos: list[float], hand_pos: tuple[float, float]
    ) -> UpperBodyCommandArray:
        msg = UpperBodyCommandArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.header.sequence = self.sequence
        msg.source = self.source
        msg.hand_sub_mode = UpperBodyCommandArray.HAND_CLAW_OPEN_CLOSE
        msg.head_pos = [0.0, 0.0]
        msg.arm_pos = clamp_arm_positions(arm_pos)
        msg.hand_pos = [clamp_hand_position(hand_pos[0]), clamp_hand_position(hand_pos[1])]
        self.sequence += 1
        return msg

    def build_hand_command_msg(self, hand_pos: tuple[float, float]) -> HandCommandArray:
        msg = HandCommandArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.header.sequence = self.sequence
        msg.left_hand_type = HandType(value=HandType.CLAW)
        msg.right_hand_type = HandType(value=HandType.CLAW)
        msg.left_hands = [
            HandCommand(
                name='left_claw_joint',
                position=clamp_hand_position(hand_pos[0]),
                velocity=1.0,
                acceleration=1.0,
                deceleration=1.0,
                effort=1.0,
            )
        ]
        msg.right_hands = [
            HandCommand(
                name='right_claw_joint',
                position=clamp_hand_position(hand_pos[1]),
                velocity=1.0,
                acceleration=1.0,
                deceleration=1.0,
                effort=1.0,
            )
        ]
        self.sequence += 1
        return msg

    def publish_upper_body(self, arm_pos: list[float], hand_pos: tuple[float, float]) -> None:
        self.upper_pub.publish(self.build_upper_body_msg(arm_pos, hand_pos))
        rclpy.spin_once(self, timeout_sec=0.0)

    def publish_hand(self, hand_pos: tuple[float, float]) -> None:
        self.hand_pub.publish(self.build_hand_command_msg(hand_pos))
        rclpy.spin_once(self, timeout_sec=0.0)

    def execute_arm_trajectory(
        self,
        start_arm: list[float],
        goal_arm: list[float],
        hand_pos: tuple[float, float],
        duration: float,
        *,
        cancel_requested: Callable[[], bool] = lambda: False,
    ) -> None:
        safe_start = clamp_arm_positions(start_arm)
        safe_goal = clamp_arm_positions(goal_arm)
        if duration <= 0.0:
            self.publish_upper_body(safe_goal, hand_pos)
            return
        waypoints = interpolate_arm_pos(
            safe_start, safe_goal, duration=duration, rate_hz=self.publish_hz
        )
        for index, waypoint in enumerate(waypoints):
            if cancel_requested() or not rclpy.ok():
                break
            self.publish_upper_body(waypoint.arm_pos, hand_pos)
            if index + 1 < len(waypoints):
                time.sleep(waypoint.duration)

    def format_telemetry(self, state: UpperBodyTeleopState) -> str:
        measured = self.latest_arm_pos or state.arm_pos
        hands = self.latest_hand_pos or (state.hand_pos[0], state.hand_pos[1])
        lines = [
            f'Mode={state.mode} | Side={state.active_side} | '
            f'Joint={state.selected_joint + 1} ({JOINT_SHORT_LABELS[state.selected_joint]}) | '
            f'MC={state.mc_mode}',
            f'Hands measured=(L={hands[0]:.3f}, R={hands[1]:.3f}) '
            f'target=(L={state.hand_pos[0]:.3f}, R={state.hand_pos[1]:.3f})',
            'Left  arm (rad): ' + ', '.join(f'{v:+.3f}' for v in measured[:7]),
            'Right arm (rad): ' + ', '.join(f'{v:+.3f}' for v in measured[7:]),
        ]
        if self.solver is not None:
            left_xyz = self.solver.fk_xyz(ArmSide.LEFT, measured)
            right_xyz = self.solver.fk_xyz(ArmSide.RIGHT, measured)
            right_rpy = self.solver.fk_rpy(ArmSide.RIGHT, measured)
            lines.append(
                f'Left  EE xyz: [{left_xyz[0]:+.3f}, {left_xyz[1]:+.3f}, {left_xyz[2]:+.3f}]'
            )
            lines.append(
                f'Right EE xyz: [{right_xyz[0]:+.3f}, {right_xyz[1]:+.3f}, {right_xyz[2]:+.3f}] '
                f'rpy: [{right_rpy[0]:+.2f}, {right_rpy[1]:+.2f}, {right_rpy[2]:+.2f}]'
            )
        return '\n'.join(lines)


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='Keyboard upper-body teleop for X2 14-DoF arms and OmniPicker grippers.'
    )
    parser.add_argument('--side', choices=('left', 'right'), default='right')
    parser.add_argument('--mode', choices=('cartesian', 'joint'), default='cartesian')
    parser.add_argument('--joint-step', type=float, default=0.05)
    parser.add_argument('--cartesian-step', type=float, default=0.02)
    parser.add_argument('--hand-step', type=float, default=0.10)
    parser.add_argument('--source', default=DEFAULT_SOURCE)
    parser.add_argument('--no-sim-time', action='store_true')
    parser.add_argument('--skip-mode-switch', action='store_true')
    return parser


def main(argv=None) -> int:
    args, ros_args = build_arg_parser().parse_known_args(argv)
    rclpy.init(args=ros_args)
    node = UpperBodyTeleopNode(use_sim_time=not args.no_sim_time, source=args.source)
    terminal = None
    terminal_owned = False
    previous_settings = None
    keep_running = True

    def request_stop(_signum, _frame):
        nonlocal keep_running
        keep_running = False

    previous_sigterm = signal.signal(signal.SIGTERM, request_stop)
    try:
        if not args.no_sim_time and not node.wait_for_clock(timeout_sec=5.0):
            node.get_logger().warning(
                'No /clock received within 5 s; continuing with current clock'
            )
        if not args.skip_mode_switch:
            node.prepare_upper_body_mode()
        arm_pos, hand_pos = node.wait_for_initial_state(timeout_sec=5.0)
        state = UpperBodyTeleopState(
            arm_pos,
            hand_pos,
            solver=node.solver,
            joint_step=args.joint_step,
            cartesian_step=args.cartesian_step,
            hand_step=args.hand_step,
            active_side=args.side,
            mode=args.mode,
        )

        try:
            terminal = open('/dev/tty', 'r', encoding='utf-8', errors='ignore')
            terminal_owned = True
        except OSError:
            if not sys.stdin.isatty():
                raise
            terminal = sys.stdin
        previous_settings = termios.tcgetattr(terminal.fileno())
        tty.setcbreak(terminal.fileno())
        print(HELP, flush=True)
        print(node.format_telemetry(state), flush=True)

        while keep_running and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            readable, _, _ = select.select([terminal], [], [], 0.05)
            if not readable:
                continue
            key = terminal.read(1)
            if key == '':
                break
            start_arm = list(node.latest_arm_pos or state.arm_pos)
            action = state.handle_key(key)
            if action.should_exit:
                break
            if action.kind == 'arm' and action.target_arm is not None:
                node.execute_arm_trajectory(
                    start_arm,
                    action.target_arm,
                    action.target_hands or (state.hand_pos[0], state.hand_pos[1]),
                    action.duration,
                    cancel_requested=lambda: not keep_running,
                )
            elif action.kind == 'hand' and action.target_hands is not None:
                node.publish_hand(action.target_hands)
            elif action.kind == 'mode' and action.mc_mode is not None:
                try:
                    node.set_mc_mode(action.mc_mode)
                except RuntimeError as error:
                    print(f'[teleop] {error}', flush=True)
                    continue
            elif action.kind == 'hold':
                if node.latest_arm_pos is not None:
                    state.sync_measured(node.latest_arm_pos, node.latest_hand_pos)
                node.publish_upper_body(state.arm_pos, (state.hand_pos[0], state.hand_pos[1]))
            elif action.kind == 'status':
                print(node.format_telemetry(state), flush=True)
                continue
            print(f'[teleop] {action.detail}', flush=True)
    except (KeyboardInterrupt, EOFError):
        pass
    except OSError as error:
        node.get_logger().error(f'Cannot read controlling terminal: {error}')
        return 1
    finally:
        if terminal is not None and previous_settings is not None:
            termios.tcsetattr(terminal.fileno(), termios.TCSADRAIN, previous_settings)
        if terminal is not None and terminal_owned:
            terminal.close()
        signal.signal(signal.SIGTERM, previous_sigterm)
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
