"""Exercise direct localization and rewind handling through an isolated ROS graph."""

import json
import time

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from eldercare_delivery.navigation.executor import ElderCareNavigationExecutor


@pytest.fixture
def graph():
    rclpy.init(domain_id=193)
    navigation = ElderCareNavigationExecutor()
    fixture = rclpy.create_node('localization_input_fixture')
    executor = SingleThreadedExecutor()
    executor.add_node(navigation)
    executor.add_node(fixture)
    outputs = []
    fixture.create_subscription(Odometry, '/odom', outputs.append, 10)
    localization = fixture.create_publisher(Odometry, '/slam/lidar_odom', 10)
    state = fixture.create_publisher(String, '/x2_sim/localization/state', 10)
    transforms = fixture.create_publisher(TFMessage, '/tf', 10)
    clock = fixture.create_publisher(Clock, '/clock', 10)

    def spin_until(predicate):
        deadline = time.monotonic() + 5
        while not predicate() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
        assert predicate(), 'ROS localization graph did not reach the expected state'

    def locate(generation):
        state.publish(
            String(
                data=json.dumps(
                    dict(
                        session_id='fixture',
                        generation=generation,
                        state='located',
                        located_stamp_sec=0,
                        located_stamp_nanosec=0,
                    )
                )
            )
        )
        spin_until(lambda: navigation.localization_epoch == ('fixture', generation))

    def sample(stamp, x):
        message = Odometry()
        message.header.frame_id = 'map'
        message.child_frame_id = 'torso_link'
        message.header.stamp.sec = stamp
        message.pose.pose.position.x = x
        message.pose.pose.position.z = 1.0
        message.pose.pose.orientation.w = 1.0
        localization.publish(message)
        return message

    def transform(stamp):
        message = TransformStamped()
        message.header.frame_id = 'torso_link'
        message.child_frame_id = 'base_link'
        message.header.stamp.sec = stamp
        message.transform.translation.z = -0.3
        message.transform.rotation.w = 1.0
        transforms.publish(TFMessage(transforms=[message]))

    try:
        spin_until(
            lambda: localization.get_subscription_count()
            and state.get_subscription_count()
            and transforms.get_subscription_count()
        )
        yield navigation, fixture, outputs, spin_until, locate, sample, transform, clock
    finally:
        executor.shutdown()
        navigation.tf_listener.unregister()
        navigation.destroy_node()
        fixture.destroy_node()
        rclpy.shutdown()


def test_executor_pairs_late_tf_and_is_the_only_base_odometry_publisher(graph):
    navigation, fixture, outputs, spin_until, locate, sample, transform, _ = graph
    locate(1)
    message = sample(7, 2.0)
    spin_until(lambda: bool(navigation.localization_input.pending))
    assert navigation.latest_odometry is None and outputs == []
    transform(7)
    spin_until(lambda: len(outputs) == 1)
    assert outputs[0] == navigation.latest_odometry
    assert outputs[0].header.stamp == message.header.stamp
    assert outputs[0].child_frame_id == 'base_link'
    assert outputs[0].pose.pose.position.z == pytest.approx(0.7)
    assert outputs[0].twist.twist.linear.x == 0.0
    publishers = fixture.get_publishers_info_by_topic('/odom')
    assert [entry.node_name for entry in publishers] == ['eldercare_navigation_executor']
    subscriptions = fixture.get_subscriptions_info_by_topic('/odom')
    assert 'eldercare_navigation_executor' not in [entry.node_name for entry in subscriptions]
    locate(2)
    assert navigation.latest_odometry is None
    sample(1, 200.0)
    transform(1)
    spin_until(lambda: len(outputs) == 2)
    assert outputs[1].twist.twist.linear.x == 0.0


def test_simulation_clock_rewind_revokes_cached_pose_and_velocity(graph):
    navigation, _, outputs, spin_until, locate, sample, transform, clock = graph
    navigation.set_parameters([Parameter('use_sim_time', value=True)])
    clock.publish(Clock(clock=rclpy.time.Time(seconds=100).to_msg()))
    spin_until(lambda: navigation.get_clock().now().nanoseconds == 100 * 10**9)
    locate(1)
    sample(100, 2.0)
    transform(100)
    spin_until(lambda: len(outputs) == 1)
    clock.publish(Clock(clock=rclpy.time.Time(seconds=1).to_msg()))
    spin_until(lambda: navigation.get_clock().now().nanoseconds == 10**9)
    assert navigation.latest_odometry is None
    assert not navigation.localization_input.pending
    assert navigation.localization_received == 0.0
    locate(2)
    sample(2, 200.0)
    transform(2)
    spin_until(lambda: len(outputs) == 2)
    assert outputs[-1].twist.twist.linear.x == 0.0
