"""An SDK BEST_EFFORT hand command must reach the motion observer."""

import time

import rclpy
from aimdk_msgs.msg import HandCommandArray
from rclpy.qos import QoSProfile, ReliabilityPolicy

from eldercare_delivery.runtime.observation import RuntimeObservation


def test_motion_observer_receives_best_effort_hand_commands(tmp_path):
    rclpy.init()
    observer = RuntimeObservation(tmp_path, use_bench_time=True)
    producer = rclpy.create_node('hand_command_observation_fixture')
    publisher = producer.create_publisher(
        HandCommandArray,
        '/aima/hal/joint/hand/command',
        QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
    )
    try:
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline and not observer.motion:
            # NONE types and empty arrays are a no-op for physical hands.
            publisher.publish(HandCommandArray())
            rclpy.spin_once(observer, timeout_sec=0.02)
            rclpy.spin_once(producer, timeout_sec=0.02)
        assert observer.motion, 'BEST_EFFORT command did not reach the motion observer'
    finally:
        producer.destroy_node()
        observer.destroy_node()
        observer.evidence.close()
        rclpy.shutdown()
