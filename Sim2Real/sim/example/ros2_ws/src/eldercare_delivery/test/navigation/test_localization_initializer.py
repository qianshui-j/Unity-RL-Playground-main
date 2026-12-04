import json
from types import SimpleNamespace
from unittest.mock import Mock

from std_msgs.msg import String
from eldercare_delivery.navigation import localization_initializer as module


def initializer(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(module.time, 'monotonic', lambda: now[0])
    node = object.__new__(module.LocalizationInitializer)
    node.state = {}
    node.received = 0.0
    node.session = 'player'
    node.future = None
    node.requested_at = None
    node.pose_sent = False
    node.map_id = None
    node.before_epoch = None
    node.future_started_at = 0.0
    node.waiting_epoch = None
    node.waiting_since = None
    node.command, node.pose, node.client = Mock(), Mock(), Mock()
    node.pose.get_subscription_count.return_value = 1
    node.client.service_is_ready.return_value = True
    future = Mock()
    future.done.return_value = True
    future.result.return_value = SimpleNamespace(code=0, map_id=1)
    node.client.call_async.return_value = future
    values = dict(map_name='eldercare', initial_pixel_u=51.0, initial_pixel_v=26.0, initial_yaw=0.6)
    node.get_parameter = lambda name: SimpleNamespace(value=values[name])
    node.get_logger = Mock()
    return node, now


def receive(node, state, generation, map_name='eldercare'):
    node.receive_state(
        String(
            data=json.dumps(
                dict(
                    state=state,
                    generation=generation,
                    session_id='player',
                    map_id=1,
                    map_name=map_name,
                )
            )
        )
    )


def test_protocol_orders_map_query_command_delay_pose_and_rearms_after_reset(monkeypatch):
    node, now = initializer(monkeypatch)
    receive(node, 'idle', 0)
    node.tick()
    node.tick()
    assert node.command.publish.call_args[0][0].data == 'start_relocalization:1'
    receive(node, 'waiting_for_pose', 1)
    now[0] = 100.5
    node.tick()
    node.pose.publish.assert_not_called()
    now[0] = 101.2
    receive(node, 'waiting_for_pose', 1)
    node.tick()
    pose = node.pose.publish.call_args[0][0]
    assert (pose.position.x, pose.position.y, pose.position.z) == (51.0, 26.0, 0.0)
    assert pose.orientation.z != 0.0
    receive(node, 'located', 1)
    node.tick()
    assert node.requested_at is None
    receive(node, 'idle', 2)
    node.tick()
    node.tick()
    assert node.command.publish.call_count == 2


def test_other_map_request_is_not_overwritten(monkeypatch):
    node, _ = initializer(monkeypatch)
    receive(node, 'waiting_for_pose', 1, 'other')
    node.tick()
    node.client.call_async.assert_not_called()
    node.command.publish.assert_not_called()


def test_pose_delay_starts_after_the_new_waiting_state_not_command_transmission(monkeypatch):
    node, now = initializer(monkeypatch)
    receive(node, 'idle', 0)
    node.tick()
    node.tick()
    now[0] = 100.6
    receive(node, 'waiting_for_pose', 1)
    now[0] = 101.2
    receive(node, 'waiting_for_pose', 1)
    node.tick()
    node.pose.publish.assert_not_called()
    now[0] = 101.75
    receive(node, 'waiting_for_pose', 1)
    node.tick()
    node.pose.publish.assert_called_once()


def test_initial_pose_waits_for_its_actual_reader(monkeypatch):
    node, now = initializer(monkeypatch)
    receive(node, 'idle', 0)
    node.tick()
    node.tick()
    receive(node, 'waiting_for_pose', 1)
    now[0] = 101.2
    receive(node, 'waiting_for_pose', 1)
    node.pose.get_subscription_count.return_value = 0
    node.tick()
    node.pose.publish.assert_not_called()
    node.pose.get_subscription_count.return_value = 1
    node.tick()
    node.pose.publish.assert_called_once()


def test_missing_map_and_service_timeout_do_not_send_pose_or_command(monkeypatch):
    node, now = initializer(monkeypatch)
    receive(node, 'idle', 0)
    node.tick()
    node.future.result.return_value.code = 1
    node.tick()
    node.command.publish.assert_not_called()
    receive(node, 'idle', 1)
    node.tick()
    node.future.done.return_value = False
    now[0] = 111.0
    receive(node, 'idle', 1)
    node.tick()
    node.client.call_async.return_value.cancel.assert_called_once()
    node.pose.publish.assert_not_called()
