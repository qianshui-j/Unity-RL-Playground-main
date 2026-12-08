"""Unit tests for upper-body 14-DoF and gripper teleoperation state machine."""

from types import SimpleNamespace
import pytest

from eldercare_delivery.workflow.delivery import INITIAL
from eldercare_delivery.workflow.upper_body_teleop import (
    ARM_JOINT_LIMITS,
    UpperBodyTeleopState,
    clamp_arm_positions,
    clamp_hand_position,
)


class _StubIKSolver:
    def __init__(self, *, pose_success: bool = True, pos_success: bool = True):
        self.pose_success = pose_success
        self.pos_success = pos_success
        self.last_target = None

    def ready_arm_pos(self):
        return [-0.35, 0.45, 0.0, -1.0, 0.0, 0.15, 0.0, -0.35, -0.45, 0.0, -1.0, 0.0, 0.15, 0.0]

    def fk_xyz(self, _side, _arm_pos):
        return [0.35, -0.20, 0.15]

    def fk_rpy(self, _side, _arm_pos):
        return [0.0, 0.0, 0.0]

    def solve_pose(self, _side, target_xyz, _target_rpy, current_arm_pos=None, **_kwargs):
        self.last_target = list(target_xyz)
        arm = list(current_arm_pos)
        arm[7] = max(ARM_JOINT_LIMITS[7][0], arm[7] - 0.05)
        return SimpleNamespace(
            success=self.pose_success,
            arm_pos=arm,
            final_xyz=list(target_xyz),
            error_norm=0.0 if self.pose_success else 0.12,
        )

    def solve_position(self, _side, target_xyz, current_arm_pos=None, **_kwargs):
        self.last_target = list(target_xyz)
        arm = list(current_arm_pos)
        arm[10] = min(ARM_JOINT_LIMITS[10][1], arm[10] + 0.05)
        return SimpleNamespace(
            success=self.pos_success,
            arm_pos=arm,
            final_xyz=list(target_xyz),
            error_norm=0.0 if self.pos_success else 0.25,
        )


def test_clamp_arm_and_hand_positions():
    extreme = [-10.0] * 7 + [10.0] * 7
    clamped = clamp_arm_positions(extreme)
    for index in range(7):
        assert clamped[index] == pytest.approx(ARM_JOINT_LIMITS[index][0])
    for index in range(7, 14):
        assert clamped[index] == pytest.approx(ARM_JOINT_LIMITS[index][1])

    assert clamp_hand_position(-0.5) == 0.0
    assert clamp_hand_position(1.7) == 1.0
    with pytest.raises(ValueError):
        clamp_arm_positions([0.0] * 13)
    with pytest.raises(ValueError):
        clamp_hand_position(float('nan'))


def test_joint_selection_stepping_and_arm_switch():
    state = UpperBodyTeleopState(INITIAL, (1.0, 1.0), solver=None, joint_step=0.10)
    assert state.mode == 'joint'
    assert state.active_side == 'right'

    # Select elbow (joint 4 -> index 3 on right arm -> global 10)
    info = state.handle_key('4')
    assert info.kind == 'info'
    assert state.selected_global_joint == 10

    before = state.arm_pos[10]
    act = state.handle_key(']')
    assert act.kind == 'arm'
    assert act.target_arm[10] == pytest.approx(before + 0.10)

    # Toggle to left arm -> global joint 3 (left_elbow_joint)
    toggle = state.handle_key('\t')
    assert toggle.kind == 'info'
    assert state.active_side == 'left'
    assert state.selected_global_joint == 3

    before_left = state.arm_pos[3]
    act_left = state.handle_key('[')
    assert act_left.kind == 'arm'
    assert act_left.target_arm[3] == pytest.approx(max(ARM_JOINT_LIMITS[3][0], before_left - 0.10))


def test_cartesian_ik_stepping_and_fallback():
    solver = _StubIKSolver(pose_success=True)
    state = UpperBodyTeleopState(INITIAL, (1.0, 1.0), solver=solver, cartesian_step=0.02)
    assert state.mode == 'cartesian'

    action = state.handle_key('i')
    assert action.kind == 'arm'
    assert solver.last_target == pytest.approx([0.37, -0.20, 0.15])

    # When solve_pose fails, falls back cleanly to solve_position
    solver.pose_success = False
    solver.pos_success = True
    fallback = state.handle_key('u')
    assert fallback.kind == 'arm'
    assert solver.last_target == pytest.approx([0.35, -0.20, 0.17])

    # When both fail, pose is unchanged and action is rejected
    before = list(state.arm_pos)
    solver.pos_success = False
    rejected = state.handle_key('k')
    assert rejected.kind == 'rejected'
    assert state.arm_pos == before


def test_gripper_controls_presets_and_mode_toggle():
    solver = _StubIKSolver()
    state = UpperBodyTeleopState(
        INITIAL, (1.0, 1.0), solver=solver, hand_step=0.15, close_target=0.10
    )

    close_toggle = state.handle_key('g')
    assert close_toggle.kind == 'hand'
    assert close_toggle.hand_only is True
    assert close_toggle.target_hands == pytest.approx((1.0, 0.10))

    open_step = state.handle_key('v')
    assert open_step.target_hands == pytest.approx((1.0, 0.25))

    open_both = state.handle_key('b')
    assert open_both.target_hands == pytest.approx((1.0, 1.0))

    ready = state.handle_key('h')
    assert ready.kind == 'arm'
    assert ready.target_arm == pytest.approx(solver.ready_arm_pos())

    folded = state.handle_key('r')
    assert folded.kind == 'arm'
    assert folded.target_arm == pytest.approx(INITIAL)

    mode = state.handle_key('m')
    assert mode.kind == 'mode'
    assert mode.mc_mode == 'STAND_DEFAULT'

    exiting = state.handle_key('\x1b')
    assert exiting.should_exit is True
