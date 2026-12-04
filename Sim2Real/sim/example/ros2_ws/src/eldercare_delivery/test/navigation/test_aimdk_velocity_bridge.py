import math
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from geometry_msgs.msg import Twist
from aimdk_msgs.msg import CommonState, McInputAction
from aimdk_msgs.srv import SetMcInputSource
from rclpy.time import Time
from std_msgs.msg import String

from eldercare_delivery.navigation import velocity_bridge as MODULE


@pytest.mark.parametrize(
    'requested,expected',
    [
        ((1.2, 1.0, 1.0), (1.2, 1.0, 1.0)),
        ((-1.0, -1.0, -1.0), (-1.0, -1.0, -1.0)),
        ((2.0, 2.0, 2.0), (1.2, 1.0, 1.0)),
        ((-1.2, -2.0, -2.0), (-1.0, -1.0, -1.0)),
        ((0.6, -0.3, 0.8), (0.6, -0.3, 0.8)),
        ((0.08, 0.03, 0.02), (0.08, 0.03, 0.02)),
    ],
)
def test_new_bounds_keep_reverse_asymmetric_and_preserve_small_commands(requested, expected):
    normal = MODULE.VelocityCommand(0.5, (1.2, 1.0, 1.0), reverse_limit=1.0)
    precision = MODULE.VelocityCommand(
        normal.timeout, normal.limits, reverse_limit=normal.reverse_limit
    )
    message = Twist()
    message.linear.x, message.linear.y, message.angular.z = requested
    for command in (normal, precision):
        assert command.receive(message, 10.0)
        assert command.sample(10.1) == expected
    assert MODULE.sample_velocity_commands(normal, precision, 10.1) == expected


@pytest.mark.parametrize('reverse_limit', [0.0, -1.0, math.nan, math.inf])
def test_invalid_reverse_limit_is_rejected(reverse_limit):
    with pytest.raises(ValueError, match='reverse velocity limit'):
        MODULE.VelocityCommand(0.5, (1.2, 1.0, 1.0), reverse_limit=reverse_limit)


def test_axis_mapping_limits_and_timeout():
    command = MODULE.VelocityCommand(0.5, (0.5, 0.4, 0.8))
    msg = Twist()
    msg.linear.x, msg.linear.y, msg.angular.z = 0.3, -0.2, 0.7
    assert command.receive(msg, 10.0)
    assert command.sample(10.1) == (0.3, -0.2, 0.7)
    assert command.sample(10.5) == (0.0, 0.0, 0.0)
    assert command.sample(9.0) == (0.0, 0.0, 0.0)
    msg.linear.x, msg.linear.y, msg.angular.z = 2.0, -2.0, 3.0
    command.receive(msg, 11.0)
    assert command.sample(11.1) == (0.5, -0.4, 0.8)


@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf])
def test_invalid_velocity_clears_previous_command(value):
    command = MODULE.VelocityCommand(0.5, (0.5, 0.5, 0.8))
    msg = Twist()
    msg.linear.x = 0.3
    command.receive(msg, 1.0)
    msg.angular.z = value
    assert not command.receive(msg, 1.1)
    assert command.sample(1.2) == (0.0, 0.0, 0.0)


def test_registration_requires_both_success_code_and_state():
    response = SetMcInputSource.Response()
    assert not MODULE.registration_succeeded(response)
    response.response.state.value = CommonState.SUCCESS
    assert MODULE.registration_succeeded(response)
    response.response.header.code = 42
    assert not MODULE.registration_succeeded(response)
    assert not MODULE.registration_succeeded(None)


def test_existing_source_is_updated_after_add_rejection_without_replaying_motion(monkeypatch):
    clock = [10.0]
    requests, replies, published = [], [], []
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: clock[0])

    def call(request):
        requests.append(request)
        replies.append(Future())
        return replies[-1]

    bridge = SimpleNamespace(
        registered=False,
        registration_action=McInputAction.INPUTACTION_ADD,
        future=None,
        next_attempt=0.0,
        last_ros_time=None,
        last_clock_advance=0.0,
        source='nav2',
        priority=40,
        source_timeout=1000,
        client=SimpleNamespace(service_is_ready=lambda: True, call_async=call),
        get_clock=lambda: SimpleNamespace(now=lambda: Time(seconds=clock[0])),
        get_logger=lambda: Mock(),
        publish=published.append,
        command=MODULE.VelocityCommand(0.5, (0.2, 0.12, 0.5)),
        precision_command=MODULE.VelocityCommand(0.5, (0.2, 0.12, 0.5)),
    )
    bridge.clear_commands = lambda: MODULE.AimdkVelocityBridge.clear_commands(bridge)
    MODULE.AimdkVelocityBridge.tick(bridge)
    assert requests[-1].action.value == McInputAction.INPUTACTION_ADD
    rejected = SetMcInputSource.Response()
    rejected.response.header.code = 1
    rejected.response.state.value = CommonState.FAILURE
    replies[-1].set_result(rejected)
    clock[0] = 12.1
    MODULE.AimdkVelocityBridge.tick(bridge)
    assert requests[-1].action.value == McInputAction.INPUTACTION_MODIFY
    assert requests[-1].input_source.name == 'nav2'
    accepted = SetMcInputSource.Response()
    accepted.response.state.value = CommonState.SUCCESS
    replies[-1].set_result(accepted)
    stale = Twist()
    stale.linear.x = 0.1
    bridge.command.receive(stale, clock[0])
    clock[0] += 0.01
    MODULE.AimdkVelocityBridge.tick(bridge)
    assert bridge.registered
    assert published == [(0.0, 0.0, 0.0)]


def test_precision_stop_overrides_smoother_tail_then_expires():
    normal = MODULE.VelocityCommand(0.5, (0.5, 0.5, 0.8))
    precision = MODULE.VelocityCommand(0.5, normal.limits)
    message = Twist()
    message.linear.x = 0.08
    normal.receive(message, 10.0)
    precision.receive(message, 10.0)
    assert MODULE.sample_velocity_commands(normal, precision, 10.1) == (0.08, 0.0, 0.0)
    precision.receive(Twist(), 10.16)
    message.linear.x = 0.04
    normal.receive(message, 10.3)
    assert MODULE.sample_velocity_commands(normal, precision, 10.4) == (0.0, 0.0, 0.0)
    assert MODULE.sample_velocity_commands(normal, precision, 10.67) == (0.04, 0.0, 0.0)
    assert MODULE.sample_velocity_commands(normal, precision, 10.81) == (0.0, 0.0, 0.0)


def test_clock_rollback_and_cleared_registration_leave_no_precision_motion():
    normal = MODULE.VelocityCommand(0.5, (0.5, 0.5, 0.8))
    precision = MODULE.VelocityCommand(0.5, normal.limits)
    message = Twist()
    message.linear.x = 0.08
    normal.receive(message, 20.0)
    precision.receive(message, 20.0)
    assert MODULE.sample_velocity_commands(normal, precision, 19.0) == (0.0, 0.0, 0.0)
    normal.clear()
    precision.clear()
    assert MODULE.sample_velocity_commands(normal, precision, 20.1) == (0.0, 0.0, 0.0)


@pytest.mark.parametrize(
    'timeout,limits',
    [
        (0.0, (1.0, 1.0, 1.0)),
        (math.nan, (1.0, 1.0, 1.0)),
        (0.5, (-1.0, 1.0, 1.0)),
        (0.5, (1.0, math.inf, 1.0)),
    ],
)
def test_invalid_watchdog_configuration_is_rejected(timeout, limits):
    with pytest.raises(ValueError):
        MODULE.VelocityCommand(timeout, limits)


def registered_bridge(session='old'):
    bridge = SimpleNamespace(
        control_session_id=session,
        registered=True,
        future=None,
        next_attempt=100.0,
        command=MODULE.VelocityCommand(0.5, (0.2, 0.12, 0.5)),
        precision_command=MODULE.VelocityCommand(0.5, (0.2, 0.12, 0.5)),
    )
    bridge.clear_commands = lambda: MODULE.AimdkVelocityBridge.clear_commands(bridge)
    command = Twist()
    command.linear.x = 0.2
    bridge.command.receive(command, 10.0)
    bridge.precision_command.receive(command, 10.0)
    return bridge


@pytest.mark.parametrize('previous', [None, 'old'])
def test_new_simulator_session_requires_fresh_source_registration(previous):
    bridge = registered_bridge(previous)
    MODULE.AimdkVelocityBridge.receive_control(bridge, String(data='{"session_id":"new"}'))
    assert bridge.control_session_id == 'new'
    assert not bridge.registered
    assert bridge.next_attempt == 0.0
    assert bridge.command.sample(10.1) == (0.0, 0.0, 0.0)
    assert bridge.precision_command.sample(10.1) == (0.0, 0.0, 0.0)


def test_old_pending_source_reply_cannot_register_a_new_player():
    bridge = registered_bridge()
    calls = []
    pending = SimpleNamespace(cancel=lambda: calls.append('cancel'))
    bridge.future = pending
    bridge.client = SimpleNamespace(remove_pending_request=lambda future: calls.append(future))
    MODULE.AimdkVelocityBridge.receive_control(bridge, String(data='{"session_id":"new"}'))
    assert calls == [pending, 'cancel']
    assert bridge.future is None
    assert not bridge.registered


@pytest.mark.parametrize(
    'payload',
    [
        '{"session_id":"old"}',
        '{}',
        '{"session_id":""}',
        '{"session_id":42}',
        'null',
        '[]',
        'not json',
    ],
)
def test_unchanged_or_invalid_simulation_feedback_does_not_disrupt_real_registration(payload):
    bridge = registered_bridge()
    MODULE.AimdkVelocityBridge.receive_control(bridge, String(data=payload))
    assert bridge.registered
    assert bridge.next_attempt == 100.0
    assert bridge.command.sample(10.1) == (0.2, 0.0, 0.0)


def test_changed_motion_waits_for_the_next_unity_clock_sample_but_stop_is_immediate():
    now = [10.0]
    bridge = SimpleNamespace(
        get_clock=lambda: SimpleNamespace(now=lambda: Time(seconds=now[0])),
        publisher=Mock(),
        source='nav2',
        sequence=0,
        last_command_stamp=None,
    )

    def publish(values):
        MODULE.AimdkVelocityBridge.publish(bridge, values)

    publish((0.1, 0.0, 0.0))
    publish((0.2, 0.0, 0.0))
    assert bridge.publisher.publish.call_count == 1
    publish((0.0, 0.0, 0.0))
    assert bridge.publisher.publish.call_count == 2
    assert bridge.publisher.publish.call_args.args[0].forward_velocity == 0.0
    publish((0.2, 0.0, 0.0))
    assert bridge.publisher.publish.call_count == 2
    now[0] = 10.1
    publish((0.2, 0.0, 0.0))
    assert bridge.publisher.publish.call_count == 3
    assert bridge.publisher.publish.call_args.args[0].forward_velocity == 0.2


def test_new_session_clears_command_timestamp_along_with_cached_motion():
    bridge = registered_bridge()
    bridge.last_command_stamp = Time(seconds=100.0).nanoseconds
    MODULE.AimdkVelocityBridge.receive_control(bridge, String(data='{"session_id":"new"}'))
    assert bridge.last_command_stamp is None
    assert not bridge.registered
