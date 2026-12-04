"""ROS half of the real native C# / DDS integration test, on an isolated domain."""
import os
import argparse
from pathlib import Path
import time

import rclpy
from example_interfaces.srv import AddTwoInts
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Int32


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--windows-bridge", action="store_true")
    args = parser.parse_args()
    configuration = "cyclonedds-windows.xml" if args.windows_bridge else "cyclonedds.xml"
    os.environ["CYCLONEDDS_URI"] = str(
        Path(__file__).resolve().parents[3] / "Assets/StreamingAssets/ZenohBridge" / configuration)
    rclpy.init()
    node = rclpy.create_node("x02_zenoh_probe")
    observed = {}

    def record(name, message):
        observed[name] = message.data

    def add(request, response):
        response.sum = request.a + request.b
        observed["served"] = response.sum
        return response

    node.create_subscription(Int32, "/x02_zenoh/from_unity",
                             lambda message: record("topic", message), 10)
    node.create_subscription(Int32, "/x02_zenoh/latched",
                             lambda message: record("latched", message),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    publisher = node.create_publisher(Int32, "/x02_zenoh/to_unity", 10)
    node.create_service(AddTwoInts, "/x02_zenoh/ros_add", add)
    client = node.create_client(AddTwoInts, "/x02_zenoh/unity_add")
    result = None
    deadline = time.monotonic() + 40
    reliable_reader_observed = False
    try:
        while time.monotonic() < deadline:
            for endpoint in node.get_subscriptions_info_by_topic("/x02_zenoh/to_unity"):
                qos = endpoint.qos_profile
                assert qos.reliability == ReliabilityPolicy.RELIABLE, qos
                assert qos.durability == DurabilityPolicy.VOLATILE, qos
                reliable_reader_observed = True
            publisher.publish(Int32(data=43))
            rclpy.spin_once(node, timeout_sec=0.05)
            if result is None and client.service_is_ready():
                result = client.call_async(AddTwoInts.Request(a=17, b=25))
            if result is not None and result.done():
                observed["reply"] = result.result().sum
            if reliable_reader_observed and observed == {"topic": 42, "latched": 99, "served": 42, "reply": 42}:
                print("PASS ROS Humble: RELIABLE/VOLATILE reader, bidirectional topics/services and late transient-local subscription.", flush=True)
                return
        raise TimeoutError(f"DDS exchange incomplete: {observed}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
