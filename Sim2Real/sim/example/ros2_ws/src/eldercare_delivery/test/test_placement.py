import math
from types import SimpleNamespace
from unittest.mock import Mock
import pytest
from eldercare_delivery.workflow import placement as MODULE

PROFILE_MODULE = MODULE


def test_carry_restores_upper_body_initial_joints_without_cartesian_raise(monkeypatch):
    from eldercare_delivery.workflow.delivery import INITIAL
    from eldercare_delivery.workflow import claw_hold

    node = SimpleNamespace(
        latest={
            'control': {'standing': True},
            'competition': {'judge_metrics': {'target_held': True}},
        },
        wait_for_arm_positions=lambda *_args: dict.fromkeys(MODULE.ARM_POS_ORDER, 0.0),
        wait=Mock(),
        command=SimpleNamespace(execute_arm=Mock()),
        healthy=lambda: True,
    )
    monkeypatch.setattr(claw_hold, 'wait_for_claw_hold', Mock())
    monkeypatch.setattr(claw_hold, 'require_claw_hold', Mock())
    monkeypatch.setattr(MODULE, 'wait_arm_tracking', Mock())
    MODULE.prepare_carry(node)
    args = node.command.execute_arm.call_args.args
    assert args[1] == pytest.approx(INITIAL)
    assert args[3] == (0.0, 0.1)
    assert node.last_arm_command == INITIAL


def test_short_placement_moves_reduce_idle_time_but_keep_joint_travel_speed_bound():
    start = [0.0] * 14
    assert MODULE.planned_motion_seconds(start, [[0.1] * 14]) == 1.5
    assert MODULE.planned_motion_seconds(
        start, [[0.2] * 14, [0.4] * 14, [0.6] * 14]
    ) == pytest.approx(2.25)
    with pytest.raises(ValueError, match='invalid placement joint trajectory'):
        MODULE.planned_motion_seconds(start, [[math.inf] * 14])


def test_placement_height_uses_actual_grasp_offset_and_original_support_heights():
    assert MODULE.measured_placement_height(0.8, 0.95, 0.99) == pytest.approx(0.985)
    assert MODULE.measured_placement_height(0.8, 0.94, 0.99) == pytest.approx(0.995)


@pytest.mark.parametrize('failed_waypoint, stage', [(1, 'raise'), (2, 'over_tray')])
def test_failed_placement_preplanning_never_moves_arms_or_opens_hands(
    monkeypatch, failed_waypoint, stage
):
    desired = MODULE.np.asarray([0.1] * 14)
    solutions = [SimpleNamespace(success=True, arm_pos=desired)] * (failed_waypoint - 1)
    solutions.append(SimpleNamespace(success=False, arm_pos=desired))
    solver = SimpleNamespace(
        fk_xyz=lambda *args: [0.25, -0.28, 0.33],
        fk_rpy=lambda *args: [math.pi, -math.pi / 2, 0.0],
        solve_6d=Mock(side_effect=solutions),
    )
    node = SimpleNamespace(
        latest={
            'control': {'standing': True},
            'competition': {'target_index': 3, 'judge_metrics': {'target_held': True}},
            'targets': SimpleNamespace(
                header=SimpleNamespace(frame_id='map'),
                poses=[None, None, None, SimpleNamespace(position=SimpleNamespace(z=0.95))],
            ),
        },
        initial_target_height_m=0.8,
        received={'targets': MODULE.time.monotonic()},
        q=lambda: [0.0] * 14,
        wait_for_arm_positions=lambda *_args: dict.fromkeys(MODULE.ARM_POS_ORDER, 0.0),
        command=SimpleNamespace(execute_arm=Mock()),
        wait=Mock(),
        phase=Mock(),
        mode=Mock(),
    )
    monkeypatch.setattr(MODULE, 'NativeX2ArmIKSolver', lambda config: solver)
    monkeypatch.setattr(
        MODULE,
        'transform',
        lambda node, parent, child: MODULE.pin.SE3.Identity()
        if parent == 'base_link'
        else MODULE.pin.SE3(MODULE.np.eye(3), MODULE.np.asarray([0.77, 1.75, 0.96])),
    )
    with pytest.raises(RuntimeError, match=stage + ' IK failed'):
        MODULE.place(node)
    node.command.execute_arm.assert_not_called()


@pytest.mark.parametrize(
    'values',
    [
        (math.nan, 0.95, 0.99),
        (0.8, math.inf, 0.99),
        (0.8, 0.95, math.nan),
        (True, 0.95, 0.99),
        (0.8, 0.95, False),
        (0.8, 0.93, 0.99),
        (0.8, 1.1, 0.99),
    ],
)
def test_measured_height_never_clips_invalid_geometry_into_the_tool_envelope(values):
    with pytest.raises(ValueError):
        MODULE.measured_placement_height(*values)


def test_unity_mean_opening_bounds_asymmetric_fingers_without_a_model():
    monotonic_release_openings = PROFILE_MODULE.monotonic_release_openings
    for fingers in ((0.3, 0.5), (0.1, 0.7), (0.9, 0.2), (1.0, 1.0), (0.0, 0.0)):
        openings = monotonic_release_openings(sum(fingers) / 2)
        assert len(openings) == 4 and openings[-1] == 1.0
        assert all(0.0 <= a <= b <= 1.0 for a, b in zip(openings, openings[1:]))
        assert openings[0] >= max(fingers)


def test_release_rejects_invalid_actual_hand_openings():
    monotonic_release_openings = PROFILE_MODULE.monotonic_release_openings
    for opening in (None, True, float('nan'), float('inf'), -0.01, 1.01, [0.2, 0.3]):
        with pytest.raises(ValueError, match='measured hand opening'):
            monotonic_release_openings(opening)


@pytest.mark.parametrize(
    'target_index,measured_opening,expected_tool_x',
    [(1, 0.4, 0.735), (2, 0.15, 0.735), (2, 0.4, 0.735), (3, 0.15, 0.730), (3, 0.4, 0.730)],
)
def test_profile_release_reads_real_joint_state_and_preserves_target_release_order(
    monkeypatch, target_index, measured_opening, expected_tool_x
):
    module = PROFILE_MODULE
    desired = module.np.asarray([0.1] * 14)
    solver = SimpleNamespace(
        fk_xyz=lambda side, q: [0.25, -0.23, 0.33],
        fk_rpy=lambda side, q: [math.pi, -math.pi / 2, 0.0],
        solve_6d=Mock(return_value=SimpleNamespace(success=True, arm_pos=desired)),
        clip_arm_pos=lambda positions: positions,
        solve_position=Mock(return_value=SimpleNamespace(success=True, arm_pos=desired)),
    )
    node = SimpleNamespace(
        latest={
            'control': {'standing': True},
            'competition': {
                'target_index': target_index,
                'state': 'running',
                'judge_metrics': {'target_held': True},
            },
        },
        received={'joints': module.time.monotonic()},
        q=lambda: [0.0] * 14,
        wait_for_arm_positions=Mock(
            side_effect=[
                dict.fromkeys(module.ARM_POS_ORDER, 0.0),
                dict.fromkeys(module.ARM_POS_ORDER, 0.02),
            ]
        ),
        wait_for_hand_openings=Mock(return_value=[0.0, measured_opening]),
        command=SimpleNamespace(execute_arm=Mock()),
        wait=Mock(),
        phase=Mock(),
        mode=Mock(),
        service=Mock(),
        healthy=lambda: True,
    )
    if target_index == 3:
        # Distinct solved poses expose whether withdrawal precedes the full sweep.
        solver.solve_6d.side_effect = lambda _side, pose, _seed: SimpleNamespace(
            success=True, arm_pos=module.np.asarray([*pose[:3], *([0.1] * 11)])
        )
        node.initial_target_height_m = 0.8
        node.latest['targets'] = SimpleNamespace(
            header=SimpleNamespace(frame_id='map'),
            poses=[None, None, None, SimpleNamespace(position=SimpleNamespace(z=0.94))],
        )
        node.received['targets'] = node.received['competition'] = module.time.monotonic()
        node.observations = [{'wall': 0.5, 'value': {'judge_metrics': {'target_tilt_deg': 90.0}}}]
    monkeypatch.setattr(module, 'NativeX2ArmIKSolver', lambda config: solver)
    monkeypatch.setattr(module, 'wait_arm_tracking', Mock())
    monkeypatch.setattr(
        module,
        'wait_for_release_observation',
        Mock(return_value={'passed': True, 'first_released_at': 0.0, 'completed_at': 1.0}),
    )
    monkeypatch.setattr(
        module,
        'transform',
        lambda node, parent, child: module.pin.SE3.Identity()
        if parent == 'base_link'
        else module.pin.SE3(
            module.np.eye(3),
            module.np.asarray([expected_tool_x, 1.75, 0.94]),
        ),
    )
    module.place(node)
    assert node.command.execute_arm.call_args_list[0].args[0] == pytest.approx([0.02] * 14)
    assert node.wait_for_arm_positions.call_count == 2
    node.wait_for_hand_openings.assert_called_once_with('fresh Unity hand opening')
    openings = [
        call.args[3][1]
        for call in node.command.execute_arm.call_args_list
        if call.args[3][1] != 0.1
    ]
    opening_commands = [
        call for call in node.command.execute_arm.call_args_list if call.args[3][1] != 0.1
    ]
    assert len(openings) > 4
    if target_index == 1:
        planned_points = [call.args[1][:3] for call in solver.solve_6d.call_args_list]
        assert any(
            point == pytest.approx([expected_tool_x, 1.75, 0.930]) for point in planned_points
        )
        assert planned_points[-1] == pytest.approx([expected_tool_x - 0.060, 1.75, 1.010])
        assert sum(call.args[2] for call in opening_commands[:4]) == pytest.approx(2.4)
        assert openings[0] >= min(1.0, 2.0 * measured_opening)
    assert all(a <= b for a, b in zip(openings, openings[1:]))
    if target_index == 1:
        assert all(value == 1.0 for value in openings[3:])
    elif target_index == 2:
        planned_points = [call.args[1][:3] for call in solver.solve_6d.call_args_list]
        assert any(
            point == pytest.approx([expected_tool_x, 1.75, 0.940]) for point in planned_points
        )
        assert opening_commands[0].args[2] == 0.8
        assert len(set(openings[:-1])) == 1 and openings[-1] == 1.0
        assert openings[0] == max(0.45, min(1.0, 2.0 * measured_opening + 0.02))
        solver.solve_position.assert_called()
        assert all(
            call.args[1][2] > 0.94 + 0.08 - 1e-6 for call in solver.solve_position.call_args_list
        )
        assert any(
            'detached before free-orientation lift' in str(call)
            for call in node.wait.call_args_list
        )
    else:
        assert opening_commands[0].args[2] == 0.8
        assert openings[0] == min(1.0, 2.0 * measured_opening + 0.02)
        assert len(set(openings[:-1])) == 1 and openings[-1] == 1.0
        assert not module.np.allclose(opening_commands[1].args[0], opening_commands[1].args[1]), (
            'withdraw before further opening'
        )
        assert any(
            'milk detached before full opening' in str(call) for call in node.wait.call_args_list
        )
    node.phase.assert_called_with('finished')
    node.service.assert_not_called()


@pytest.mark.parametrize('tilt', [0.0, 21.0, 90.0, 180.0])
def test_free_orientation_lift_requires_support_detachment_and_stillness_not_upright(tilt):
    check = PROFILE_MODULE.detached_supported_target
    valid = dict(
        target_held=False,
        target_jaw_contact=False,
        delivery_supported=True,
        target_tilt_deg=tilt,
        target_speed_mps=0.005,
        target_angular_speed_radps=0.1,
    )
    assert check(valid)
    for key, value in (
        ('target_held', True),
        ('target_jaw_contact', True),
        ('delivery_supported', False),
        ('target_speed_mps', 0.11),
        ('target_angular_speed_radps', 0.21),
        ('target_speed_mps', float('nan')),
        ('target_angular_speed_radps', float('inf')),
    ):
        assert not check(dict(valid, **{key: value}))
    assert not check({})


def test_withdrawal_waits_for_new_arm_feedback_after_a_transient_gap():
    from eldercare_delivery.runtime.joint_feedback import JointFeedbackUnavailable

    node = SimpleNamespace(
        q=Mock(side_effect=[JointFeedbackUnavailable('AimDK arm feedback is stale'), [0.0] * 14])
    )
    assert not MODULE.measured_withdrawal_settled(node, [0.0] * 14)
    assert MODULE.measured_withdrawal_settled(node, [0.0] * 14)


def test_supported_sideways_target_may_open_but_unsupported_target_may_not():
    metrics = dict(delivery_supported=True, target_held=True, target_tilt_deg=90.0)
    assert MODULE.supported_held_target(metrics)
    assert not MODULE.supported_held_target(dict(metrics, delivery_supported=False))
    assert not MODULE.supported_held_target(dict(metrics, target_held=False))
    assert not MODULE.supported_held_target({})


def test_cup_placement_uses_inward_tool_x_and_relative_withdrawal(monkeypatch):
    module = PROFILE_MODULE
    desired = module.np.asarray([0.1] * 14)
    solver = SimpleNamespace(
        fk_xyz=lambda side, q: [0.25, -0.23, 0.33],
        fk_rpy=lambda side, q: [math.pi, -math.pi / 2, 0.0],
        solve_6d=Mock(return_value=SimpleNamespace(success=True, arm_pos=desired)),
        clip_arm_pos=lambda positions: positions,
        solve_position=Mock(return_value=SimpleNamespace(success=True, arm_pos=desired)),
    )
    node = SimpleNamespace(
        latest={
            'control': {'standing': True},
            'competition': {
                'target_index': 0,
                'state': 'running',
                'judge_metrics': {'target_held': True},
            },
        },
        received={'joints': module.time.monotonic()},
        q=lambda: [0.0] * 14,
        wait_for_arm_positions=Mock(
            side_effect=[
                dict.fromkeys(module.ARM_POS_ORDER, 0.0),
                dict.fromkeys(module.ARM_POS_ORDER, 0.02),
            ]
        ),
        wait_for_hand_openings=Mock(return_value=[0.0, 0.5]),
        command=SimpleNamespace(execute_arm=Mock()),
        wait=Mock(),
        phase=Mock(),
        mode=Mock(),
        service=Mock(),
        healthy=lambda: True,
    )
    monkeypatch.setattr(module, 'NativeX2ArmIKSolver', lambda config: solver)
    monkeypatch.setattr(module, 'wait_arm_tracking', Mock())
    monkeypatch.setattr(
        module,
        'wait_for_release_observation',
        Mock(return_value={'passed': True, 'first_released_at': 0.0, 'completed_at': 1.0}),
    )
    monkeypatch.setattr(
        module,
        'transform',
        lambda node, parent, child: module.pin.SE3.Identity()
        if parent == 'base_link'
        else module.pin.SE3(module.np.eye(3), module.np.asarray([0.735, 1.75, 0.94])),
    )
    module.place(node)
    planned_points = [call.args[1][:3] for call in solver.solve_6d.call_args_list]
    assert any(point == pytest.approx([0.735, 1.75, 0.940]) for point in planned_points)
    assert planned_points[-1] == pytest.approx([0.735 - 0.060, 1.75, 0.980])
    node.wait_for_hand_openings.assert_not_called()
    node.phase.assert_called_with('finished')
