"""Head search changes views only after an empty detection and tracks real joints."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from rclpy.time import Time

from eldercare_delivery.runtime.joint_feedback import JointFeedbackUnavailable
from eldercare_delivery.workflow.head_search import HeadSearch, SEARCH_VIEWS


def node():
    positions = {'head_yaw_joint': 0.0, 'head_pitch_joint': 0.0}
    state = SimpleNamespace(joints=[SimpleNamespace(name=name, velocity=0.0) for name in positions])
    value = SimpleNamespace(
        healthy=lambda: True,
        stop_requested=False,
        mode=Mock(),
        measured_head_positions=lambda: positions.copy(),
        latest={
            'head_joints': state,
            'rgb': SimpleNamespace(header=SimpleNamespace(stamp=Time(seconds=10.1).to_msg())),
        },
        get_clock=lambda: SimpleNamespace(now=lambda: Time(seconds=10)),
        create_publisher=Mock(return_value=Mock()),
    )
    return value, positions


@pytest.mark.parametrize(
    'recoverable_error',
    [
        'local detector found no target',
        'no valid depth near detection center',
        '视觉目标不在所选桌面',
    ],
)
def test_head_scan_stops_at_the_first_valid_new_view(recoverable_error):
    n, _ = node()
    search = HeadSearch(n, Mock())
    search.move = Mock()
    acquire = Mock(side_effect=[RuntimeError(recoverable_error), 'localized'])
    assert search.retry(acquire) == 'localized'
    assert search.move.call_count == 2
    assert search.move.call_args_list[0].args[0] != search.move.call_args_list[1].args[0]


def test_head_scan_does_not_retry_transport_or_localization_failure():
    n, _ = node()
    search = HeadSearch(n, Mock())
    search.move = Mock()
    with pytest.raises(RuntimeError, match='transport unavailable'):
        search.retry(Mock(side_effect=RuntimeError('transport unavailable')))
    assert search.move.call_count == 2  # attempted view, then original pose restored


def test_empty_scan_restores_original_pose_and_preserves_joint_limits():
    n, _ = node()
    search = HeadSearch(n, Mock())
    search.move = Mock()
    with pytest.raises(RuntimeError, match='头部搜索未找到目标'):
        search.retry(Mock(side_effect=RuntimeError('local detector found no target')))
    assert search.move.call_args.args[0] == (0.0, 0.0)
    assert all(abs(yaw) <= 0.366 and abs(pitch) <= 0.3838 for yaw, pitch in SEARCH_VIEWS)


def test_head_scan_skips_the_already_observed_pose():
    n, positions = node()
    positions.update(head_yaw_joint=0.16, head_pitch_joint=0.0)
    search = HeadSearch(n, Mock())
    search.move = Mock()
    assert search.retry(Mock(return_value='localized')) == 'localized'
    assert search.move.call_args.args[0] == (0.0, 0.0)


def test_head_move_uses_real_tracking_and_returns_to_stand_without_arm_commands():
    n, positions = node()
    search = HeadSearch(n, Mock())
    calls = []

    def wait(predicate, _description, _timeout):
        assert not predicate()
        calls.append(search.publisher.publish.call_args.args[0])
        positions.update(head_yaw_joint=0.16, head_pitch_joint=-0.18)
        assert predicate()

    n.wait = wait
    search.move((0.16, -0.18))
    assert [c.args for c in n.mode.call_args_list] == [
        ('STAND_DEFAULT',),
        ('HEAD_ONLY',),
        ('STAND_DEFAULT',),
    ]
    message = calls[0]
    assert list(message.head_pos) == [0.16, -0.18]
    assert len(message.arm_pos) == 14 and list(message.hand_pos) == []
    assert message.source == 'sdk_head_search'
    assert message.header.stamp.sec == message.header.meas_stamp.sec == 10


def test_head_move_rejects_an_out_of_range_pose_before_actuation():
    n, _ = node()
    search = HeadSearch(n, Mock())
    with pytest.raises(ValueError, match='head joint limits'):
        search.move((0.37, 0.0))
    n.mode.assert_not_called()
    search.publisher.publish.assert_not_called()


def test_head_search_honors_stop_before_entering_head_mode():
    n, _ = node()
    n.stop_requested = True
    search = HeadSearch(n, Mock())
    with pytest.raises(InterruptedError):
        search.move((0.16, 0.0))
    n.mode.assert_not_called()
    search.publisher.publish.assert_not_called()


def test_stale_head_measurements_cannot_issue_head_motion():
    n, _ = node()
    n.measured_head_positions = Mock(side_effect=JointFeedbackUnavailable('stale'))
    search = HeadSearch(n, Mock())

    def wait(predicate, *_):
        assert not predicate()
        raise RuntimeError('timeout: fresh head measurement')

    n.wait = wait
    with pytest.raises(RuntimeError, match='fresh head measurement'):
        search.move((0.16, 0.0))
    search.publisher.publish.assert_not_called()
    n.mode.assert_called_with('STAND_DEFAULT')


def test_stop_during_stand_service_does_not_enter_head_mode():
    n, _ = node()
    search = HeadSearch(n, Mock())
    n.mode.side_effect = lambda _name: setattr(n, 'stop_requested', True)
    with pytest.raises(InterruptedError):
        search.move((0.16, 0.0))
    assert [call.args for call in n.mode.call_args_list] == [('STAND_DEFAULT',)]
    search.publisher.publish.assert_not_called()


def test_epoch_change_preserves_the_original_failure_without_restore_motion():
    n, _ = node()
    changed = [False]
    original = RuntimeError('localization epoch changed during perception')

    def guard():
        if changed[0]:
            raise RuntimeError('later stale snapshot')

    def acquire():
        changed[0] = True
        raise original

    search = HeadSearch(n, Mock(), guard=guard)
    search.move = Mock()
    with pytest.raises(RuntimeError) as caught:
        search.retry(acquire)
    assert caught.value is original
    assert search.move.call_count == 1


def test_rejected_head_mode_returns_to_stand_without_publishing_joint_targets():
    n, _ = node()
    n.mode.side_effect = [None, RuntimeError('HEAD_ONLY rejected'), None]
    search = HeadSearch(n, Mock())
    with pytest.raises(RuntimeError, match='HEAD_ONLY rejected'):
        search.move((0.16, 0.0))
    assert [call.args for call in n.mode.call_args_list] == [
        ('STAND_DEFAULT',),
        ('HEAD_ONLY',),
        ('STAND_DEFAULT',),
    ]
    search.publisher.publish.assert_not_called()


def test_head_view_requires_an_image_captured_after_joint_tracking():
    n, positions = node()
    positions.update(head_yaw_joint=0.16, head_pitch_joint=0.0)
    n.latest['rgb'].header.stamp = Time(seconds=9.9).to_msg()
    search = HeadSearch(n, Mock())

    def wait(predicate, *_):
        assert not predicate()
        n.latest['rgb'].header.stamp = Time(seconds=10.1).to_msg()
        assert predicate()

    n.wait = wait
    search.move((0.16, 0.0))
