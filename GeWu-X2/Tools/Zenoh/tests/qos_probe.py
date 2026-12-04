"""Check every implemented AIMDK topic endpoint against the captured online tables."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import time

import rclpy
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy


SUBSCRIPTIONS = (
    "/aima/mc/locomotion/velocity",
    "/mc/upper_body_command",
    "/aima/hal/joint/arm/command",
    "/aima/hal/joint/hand/command",
    "/aima/hal/audio/playback",
)
PUBLICATIONS = (
    "/aima/mc/common/state",
    "/aima/hal/joint/arm/state",
    "/aima/hal/joint/hand/state",
    "/aima/hal/audio/focus_response",
    "/aima/hal/audio/play_state",
    "/aima/hal/audio/capture",
    "/agent/process_audio_output",
    "/face_ui_proxy/status",
    "/aima/hal/sensor/rgbd_head_front/rgb_camera_info",
    "/aima/hal/sensor/rgbd_head_front/rgb_image",
    "/aima/hal/sensor/rgbd_head_front/rgb_image/compressed",
    "/aima/hal/sensor/rgbd_head_front/depth_camera_info",
    "/aima/hal/sensor/rgbd_head_front/depth_image",
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--windows-bridge", action="store_true")
    args = parser.parse_args()
    if os.environ.get("ROS_DOMAIN_ID") not in ("193", "194"):
        raise RuntimeError("Use isolated ROS_DOMAIN_ID 193 or 194 with a dedicated test Player.")
    repository = Path(__file__).resolve().parents[4]
    source_path = repository / "unity/Tools/Zenoh/contracts/aimdk-qos.json"
    source_bytes = source_path.read_bytes()
    source = json.loads(source_bytes)
    expected = {}
    for page in source["sources"]:
        for row in page["qos_rows"]:
            topic = row["topic"].replace("/joint/*/", "/joint/arm/")
            if topic in SUBSCRIPTIONS + PUBLICATIONS:
                assert topic not in expected or expected[topic]["qos"] == row["qos"]
                expected[topic] = {**row, "source": page["url"]}
    assert set(expected) == set(SUBSCRIPTIONS + PUBLICATIONS), set(expected)
    configuration = "cyclonedds-windows.xml" if args.windows_bridge else "cyclonedds.xml"
    os.environ["CYCLONEDDS_URI"] = str(
        repository / "unity/Assets/StreamingAssets/ZenohBridge" / configuration)
    report = {
        "passed": False,
        "domain": os.environ["ROS_DOMAIN_ID"],
        "source_sha256": hashlib.sha256(source_bytes).hexdigest(),
        "endpoints": {},
    }
    rclpy.init()
    node = rclpy.create_node("x02_aimdk_qos_probe")
    try:
        deadline = time.monotonic() + 60
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            for topic, contract in expected.items():
                publisher = topic in PUBLICATIONS
                endpoints = (node.get_publishers_info_by_topic(topic) if publisher
                             else node.get_subscriptions_info_by_topic(topic))
                if not endpoints:
                    continue
                assert len(endpoints) == 1, (topic, "ambiguous test domain", endpoints)
                endpoint = endpoints[0]
                qos = endpoint.qos_profile
                reliability, durability = [value.strip() for value in contract["qos"].split("+")]
                actual = {
                    "direction": "publisher" if publisher else "subscription",
                    "type": endpoint.topic_type,
                    "reliability": qos.reliability.name,
                    "durability": qos.durability.name,
                    "history": qos.history.name,
                    "depth": qos.depth,
                    "source": contract["source"],
                }
                report["endpoints"][topic] = actual
                assert qos.reliability == getattr(ReliabilityPolicy, reliability), (topic, actual, contract)
                assert qos.durability == getattr(DurabilityPolicy, durability), (topic, actual, contract)
            if set(report["endpoints"]) == set(expected):
                report["passed"] = True
                print(f"PASS all {len(expected)} AIMDK DDS endpoints match the online QoS tables.", flush=True)
                return
        raise TimeoutError(f"Missing endpoints: {set(expected) - set(report['endpoints'])}")
    finally:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
