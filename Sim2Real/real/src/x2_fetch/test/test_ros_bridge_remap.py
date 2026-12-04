"""Verify the node-specific bridge permit remap in isolated ROS domain 187."""
import os
import time

import pytest

rclpy = pytest.importorskip("rclpy")
pytestmark = pytest.mark.skipif(
    os.environ.get("ROS_DOMAIN_ID") != "187" or os.environ.get("ROS_LOCALHOST_ONLY") != "1",
    reason="ROS integration requires isolated localhost domain 187")


def test_only_bridge_reads_combined_fetch_permission():
    from rclpy.node import Node
    from std_msgs.msg import Bool
    rclpy.init()
    nodes = []
    try:
        remap = ["--ros-args", "-r", "cmd_vel_to_aima_velocity:/navigation/motion_allowed:=/x2_fetch/motion_allowed"]
        bridge = Node("cmd_vel_to_aima_velocity", cli_args=remap)
        observer = Node("navigation_permission_observer", cli_args=remap)
        publisher = Node("fake_permission_publisher")
        nodes.extend([bridge, observer, publisher])
        received = {"bridge": [], "navigation": []}
        bridge.create_subscription(Bool, "/navigation/motion_allowed", lambda m: received["bridge"].append(m.data), 10)
        observer.create_subscription(Bool, "/navigation/motion_allowed", lambda m: received["navigation"].append(m.data), 10)
        nav = publisher.create_publisher(Bool, "/navigation/motion_allowed", 10)
        fetch = publisher.create_publisher(Bool, "/x2_fetch/motion_allowed", 10)
        def exchange(fetch_allowed):
            deadline = time.monotonic() + 5
            received["bridge"].clear(); received["navigation"].clear()
            while time.monotonic() < deadline:
                nav.publish(Bool(data=True)); fetch.publish(Bool(data=fetch_allowed))
                for node in nodes:rclpy.spin_once(node, timeout_sec=0.01)
                if fetch_allowed in received["bridge"] and True in received["navigation"]:return
            raise AssertionError(received)
        exchange(False)
        assert True not in received["bridge"]
        exchange(True)
    finally:
        for node in nodes:node.destroy_node()
        rclpy.shutdown()
