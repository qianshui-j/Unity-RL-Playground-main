from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from builtin_interfaces.msg import Time

from eldercare_delivery.workflow import carry as MODULE
from eldercare_delivery.workflow.delivery import INITIAL


def carry_node():
    stamp = SimpleNamespace(to_msg=lambda: Time(sec=100))
    return SimpleNamespace(
        healthy=lambda: True,
        q=lambda: INITIAL,
        get_clock=lambda: SimpleNamespace(now=lambda: stamp),
        create_publisher=Mock(return_value=Mock()),
        create_timer=Mock(),
    )


def test_loaded_navigation_keeps_initial_joint_targets_despite_torso_motion(monkeypatch):
    monkeypatch.setattr(MODULE, 'require_claw_hold', Mock())
    node = carry_node()
    carry = MODULE.CarryStabilizer(node)
    for height, tilt in [(0.64, 0.0), (0.61, 0.08), (0.68, -0.08)]:
        node.latest = {'odom': {'height': height, 'tilt': tilt}}
        carry.update()
    assert carry.publisher.publish.call_count == 3
    for call in carry.publisher.publish.call_args_list:
        assert list(call.args[0].arm_pos) == INITIAL
        assert list(call.args[0].hand_pos) == [0.0, 0.1]
    node.destroy_timer = Mock()
    node.destroy_publisher = Mock()
    carry.stop()
    node.destroy_publisher.assert_called_once_with(carry.publisher)


def test_unestablished_hold_cannot_start_loaded_posture_stream(monkeypatch):
    monkeypatch.setattr(MODULE, 'require_claw_hold', Mock(side_effect=RuntimeError('not held')))
    node = carry_node()
    with pytest.raises(RuntimeError, match='not held'):
        MODULE.CarryStabilizer(node)
    node.create_publisher.assert_not_called()


def test_lost_joint_feedback_cannot_publish_another_loaded_command(monkeypatch):
    monkeypatch.setattr(MODULE, 'require_claw_hold', Mock())
    node = carry_node()
    carry = MODULE.CarryStabilizer(node)
    node.q = Mock(side_effect=RuntimeError('stale joints'))
    with pytest.raises(RuntimeError, match='stale joints'):
        carry.update()
    carry.publisher.publish.assert_not_called()


def test_paused_carry_never_publishes_another_command(monkeypatch):
    guard = Mock()
    monkeypatch.setattr(MODULE, 'require_claw_hold', guard)
    node = carry_node()
    carry = MODULE.CarryStabilizer(node)
    node.healthy = lambda: False
    guard.reset_mock()
    carry.update()
    guard.assert_not_called()
    carry.publisher.publish.assert_not_called()
