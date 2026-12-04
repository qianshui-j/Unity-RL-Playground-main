import math
from unittest.mock import Mock

from geometry_msgs.msg import Pose, TransformStamped
from nav_msgs.msg import Odometry
import pytest
from tf2_ros import TransformException

from eldercare_delivery.navigation import localization_input as MODULE


def extrinsic():
    transform = TransformStamped()
    transform.header.frame_id = 'torso_link'
    transform.child_frame_id = 'base_link'
    transform.transform.rotation.w = 1.0
    return transform


def source_pose():
    source = Odometry()
    source.header.frame_id = 'map'
    source.header.stamp.sec = 7
    source.child_frame_id = 'torso_link'
    source.pose.pose.orientation.w = 1.0
    return source


def test_base_pose_uses_actual_extrinsic_and_preserves_height_and_timestamp():
    source = source_pose()
    source.pose.pose.position.x = 2.0
    source.pose.pose.position.y = -3.0
    source.pose.pose.position.z = 1.1
    source.pose.pose.orientation.z = math.sin(0.2)
    source.pose.pose.orientation.w = math.cos(0.2)
    torso_from_base = extrinsic()
    torso_from_base.transform.translation.x = 0.1
    torso_from_base.transform.translation.y = 0.2
    torso_from_base.transform.translation.z = -0.3
    output = MODULE.base_odometry(source, torso_from_base)
    assert output.header.frame_id == 'map'
    assert output.child_frame_id == 'base_link'
    assert output.header.stamp == source.header.stamp
    assert output.pose.pose.position.x == pytest.approx(
        2 + 0.1 * math.cos(0.4) - 0.2 * math.sin(0.4)
    )
    assert output.pose.pose.position.y == pytest.approx(
        -3 + 0.1 * math.sin(0.4) + 0.2 * math.cos(0.4)
    )
    assert output.pose.pose.position.z == pytest.approx(0.8)
    assert source.pose.pose.position.z == 1.1


def test_base_pose_keeps_roll_pitch():
    source = source_pose()
    source.pose.pose.orientation.x = math.sin(0.15)
    source.pose.pose.orientation.w = math.cos(0.15)
    output = MODULE.base_odometry(source, extrinsic())
    assert output.pose.pose.orientation.x == pytest.approx(source.pose.pose.orientation.x)


@pytest.mark.parametrize('failure', ['position', 'orientation', 'extrinsic', 'frame'])
def test_invalid_source_or_extrinsic_is_rejected(failure):
    source, transform = source_pose(), extrinsic()
    if failure == 'position':
        source.pose.pose.position.z = math.nan
    elif failure == 'orientation':
        source.pose.pose.orientation.w = 0.0
    elif failure == 'extrinsic':
        transform.transform.translation.x = math.inf
    else:
        source.header.frame_id = 'odom'
    assert MODULE.base_odometry(source, transform) is None


def test_velocity_is_measured_in_actual_base_with_vertical_and_angular_motion():
    previous, current = Pose(), Pose()
    previous.orientation.w = 1.0
    current.position.x, current.position.y, current.position.z = 0.1, 0.2, 0.3
    current.orientation.z = current.orientation.w = math.sqrt(0.5)
    velocity = MODULE.measured_twist(previous, current, 0.5)
    assert velocity.linear.x == pytest.approx(0.4)
    assert velocity.linear.y == pytest.approx(-0.2)
    assert velocity.linear.z == pytest.approx(0.6)
    assert velocity.angular.z == pytest.approx(math.pi)


def test_input_rejects_mismatched_frames_before_rewriting():
    buffer = Mock()
    buffer.lookup_transform.return_value = extrinsic()
    source = MODULE.BaseOdometryInput(buffer)
    message = Odometry()
    message.header.frame_id = 'lidar_init'
    message.child_frame_id = 'body'
    message.header.stamp.sec = 7
    source.enqueue(message)
    assert source.drain() == []


def test_input_retries_same_stamp_when_tf_arrives_later():
    buffer = Mock()
    buffer.lookup_transform.side_effect = [TransformException('not yet'), extrinsic()]
    source = MODULE.BaseOdometryInput(buffer)
    message = source_pose()
    source.enqueue(message)
    assert source.drain() == []
    (output,) = source.drain()
    assert output.header.stamp == message.header.stamp
    assert output.twist.twist.linear.x == 0.0
    assert buffer.lookup_transform.call_count == 2
    for call in buffer.lookup_transform.call_args_list:
        assert call.args[:2] == ('torso_link', 'base_link')
        assert call.args[2].nanoseconds == 7 * 10**9


def test_input_drops_expired_pair_and_duplicate_stamp(monkeypatch):
    now = [10.0]
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: now[0])
    buffer = Mock()
    buffer.lookup_transform.side_effect = TransformException('not yet')
    source = MODULE.BaseOdometryInput(buffer)
    source.enqueue(source_pose())
    assert source.drain() == []
    now[0] += 0.6
    assert source.drain() == []
    assert not source.pending
    buffer.lookup_transform.side_effect = None
    buffer.lookup_transform.return_value = extrinsic()
    source.enqueue(source_pose())
    assert len(source.drain()) == 1
    source.enqueue(source_pose())
    assert source.drain() == []


def test_reset_discards_pending_tf_and_velocity_history():
    buffer = Mock()
    buffer.lookup_transform.return_value = extrinsic()
    source = MODULE.BaseOdometryInput(buffer)
    source.enqueue(source_pose())
    assert len(source.drain()) == 1
    future = source_pose()
    future.header.stamp.sec = 100
    source.enqueue(future)
    source.reset()
    restarted = source_pose()
    restarted.header.stamp.sec = 1
    restarted.pose.pose.position.x = 200.0
    source.enqueue(restarted)
    (output,) = source.drain()
    assert output.header.stamp.sec == 1
    assert output.twist.twist.linear.x == 0.0


def test_waist_motion_changes_base_velocity_even_with_stationary_torso():
    buffer = Mock()
    first, second = extrinsic(), extrinsic()
    first.transform.translation.z = -0.3
    second.transform.translation.x = 0.1
    second.transform.translation.z = -0.2
    buffer.lookup_transform.side_effect = [first, second]
    source = MODULE.BaseOdometryInput(buffer)
    message = source_pose()
    source.enqueue(message)
    source.drain()
    message = source_pose()
    message.header.stamp.sec = 8
    source.enqueue(message)
    (output,) = source.drain()
    assert output.pose.pose.position.z == pytest.approx(-0.2)
    assert output.twist.twist.linear.x == pytest.approx(0.1)
    assert output.twist.twist.linear.z == pytest.approx(0.1)


def test_rotation_across_pi_uses_shortest_arc():
    previous, current = Pose(), Pose()
    for pose, yaw in ((previous, math.pi - 0.01), (current, -math.pi + 0.01)):
        pose.orientation.z = math.sin(yaw / 2)
        pose.orientation.w = math.cos(yaw / 2)
    assert MODULE.measured_twist(previous, current, 0.1).angular.z == pytest.approx(0.2)
