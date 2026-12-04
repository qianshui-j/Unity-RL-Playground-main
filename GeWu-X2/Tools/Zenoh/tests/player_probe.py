"""Verify Unity ROS observations and WebSocket reset."""
import argparse
import json
import os
from pathlib import Path
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from operator_client import request_operator


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--windows-bridge", action="store_true")
    parser.add_argument("--operator-url", default="ws://127.0.0.1:8765/operator/")
    args = parser.parse_args()
    configuration = "cyclonedds-windows.xml" if args.windows_bridge else "cyclonedds.xml"
    os.environ["CYCLONEDDS_URI"] = str(
        Path(__file__).resolve().parents[3] / "Assets/StreamingAssets/ZenohBridge" / configuration)
    rclpy.init()
    node = rclpy.create_node("x02_player_transport_probe")
    observations = {}
    stamps = set()
    image_stamps = {"rgb": set(), "depth": set()}

    def image(name, message):
        assert len(message.data) == message.height * message.step
        assert message.width > 0 and message.height > 0
        assert any(message.data), f"{name} contains only zeros"
        observations[name] = {
            "width": message.width, "height": message.height,
            "encoding": message.encoding, "bytes": len(message.data),
        }
        image_stamps[name].add((message.header.stamp.sec, message.header.stamp.nanosec))
        observations["exact_image_pairs"] = len(image_stamps["rgb"] & image_stamps["depth"])

    def clock(message):
        stamps.add((message.clock.sec, message.clock.nanosec))
        observations["clock_samples"] = len(stamps)

    def status(message):
        observations["status"] = json.loads(message.data)

    def calibration(message):
        assert message.k[0] > 0 and message.k[4] > 0
        observations["calibration"] = {"width": message.width, "height": message.height}

    prefix = "/aima/hal/sensor/rgbd_head_front/"
    # The original SDK uses best-effort image readers. A reliable reader can
    # mask lost IP fragments through retransmission, so test the SDK contract.
    node.create_subscription(Image, prefix + "rgb_image", lambda msg: image("rgb", msg), qos_profile_sensor_data)
    node.create_subscription(Image, prefix + "depth_image", lambda msg: image("depth", msg), qos_profile_sensor_data)
    node.create_subscription(CameraInfo, prefix + "rgb_camera_info", calibration, 1)
    node.create_subscription(Clock, "/clock", clock, 10)
    node.create_subscription(String, "/eldercare/competition/status", status, 1)
    reset_result = None
    deadline = time.monotonic() + 60
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if reset_result is None and observations.get("status", {}).get("state") == "ready":
                reset_result = request_operator(args.operator_url, "reset")
                assert reset_result["success"], reset_result["message"]
                observations["reset"] = reset_result
            if (all(key in observations for key in ("rgb", "depth", "calibration", "reset", "status"))
                    and len(stamps) >= 3
                    and observations.get("exact_image_pairs", 0) >= 3
                    and observations["status"].get("episode_id") == reset_result["episode_id"]
                    and observations["status"].get("state") == "ready"):
                services = {name for name, _ in node.get_service_names_and_types()}
                forbidden_services = {
                    "/eldercare/competition/" + operation
                    for operation in ("start", "reset", "set_paused", "start_practice")
                }
                assert not services & forbidden_services, services & forbidden_services
                topics = {name for name, _ in node.get_topic_names_and_types()}
                forbidden_topics = {
                    "/eldercare/ui/command", "/eldercare/ui/status",
                    "/eldercare/full_demo/phase", "/eldercare/competition/seed",
                    "/eldercare/competition/target_index", "/eldercare/competition/failure",
                }
                assert not topics & forbidden_topics, topics & forbidden_topics
                observations["removed_ros_operator_endpoints"] = True
                args.output.parent.mkdir(parents=True, exist_ok=True)
                args.output.write_text(json.dumps(observations, indent=2) + "\n")
                print("PASS Player: paired RGB/depth, calibration, clock, ROS status and WebSocket reset.")
                return
        raise TimeoutError(f"Player exchange incomplete: {observations.keys()}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
