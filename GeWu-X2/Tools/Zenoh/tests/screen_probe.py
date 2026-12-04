"""Exercise the actual Unity expression display through ROS 2 services and topics."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from aimdk_msgs.msg import FaceEmojiStatus
from aimdk_msgs.srv import PlayEmoji, PlayEmojiGroup
from sensor_msgs.msg import Image


IDS = [1, 10, 11, 20, 30, 31, 32, 33, 40, 50, 60, 70, 80, 90, 100, 101,
       110, 120, 130, 140, 150, 160, 170, 180, 190, 200, 210, 220]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--windows-bridge", action="store_true")
    parser.add_argument("--verify-rendering", action="store_true",
                        help="Additionally inspect the optional simulator preview images.")
    args = parser.parse_args()
    if os.environ.get("ROS_DOMAIN_ID") not in ("191", "192", "193", "194"):
        raise RuntimeError("Use a dedicated test Player in domain 191–194.")
    configuration = "cyclonedds-windows.xml" if args.windows_bridge else "cyclonedds.xml"
    os.environ["CYCLONEDDS_URI"] = str(
        Path(__file__).resolve().parents[3] / "Assets/StreamingAssets/ZenohBridge" / configuration)
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node("x02_screen_probe")
    statuses, images = [], []
    events = []
    report = {"passed": False, "expressions": [], "checks": [],
              "standard_interfaces_only": not args.verify_rendering}
    status_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(FaceEmojiStatus, "/face_ui_proxy/status", statuses.append, status_qos)
    if args.verify_rendering:
        node.create_subscription(Image, "/x2_sim/screen/image", images.append,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    single = node.create_client(PlayEmoji, "/aimdk_5Fmsgs/srv/PlayEmoji")
    group = node.create_client(PlayEmojiGroup, "/aimdk_5Fmsgs/srv/PlayEmojiGroup")

    def wait(predicate, label, seconds=12):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if predicate():
                return
        raise TimeoutError(label)

    def call(client, request):
        wait(client.service_is_ready, "service discovery", 30)
        future = client.call_async(request)
        wait(future.done, "service response")
        response = future.result()
        # The screen guide explicitly reserves this header as UNKNOWN(0);
        # screen success is the outer bool, unlike the audio service headers.
        assert response.header.status.value == 0
        assert response.header.header.code == 0
        events.append({"success": response.success, "message": response.message})
        return response

    def play(emotion_id, priority=20, mode=2):
        return call(single, PlayEmoji.Request(emotion_id=emotion_id, mode=mode, priority=priority))

    try:
        # A late best-effort reader need not receive the previous idle event.
        # The service can initiate playback and its live status/heartbeats.
        assert play(90).success
        wait(lambda: statuses and statuses[-1].e_id == 90 and statuses[-1].status == 2, "happy status")
        original = statuses[-1].trace_id
        assert not play(180, 19).success
        assert statuses[-1].e_id == 90 and statuses[-1].trace_id == original
        assert play(180, 20).success
        wait(lambda: statuses[-1].e_id == 180 and statuses[-1].trace_id != original, "equal preemption")
        assert not play(2, 21).success
        assert not play(90, 21, 0).success
        assert not call(group, PlayEmojiGroup.Request(emotion_ids=[], mode=1, priority=21)).success
        assert not call(group, PlayEmojiGroup.Request(emotion_ids=[90, 2], mode=1, priority=21)).success
        report["checks"].append("priority and invalid requests preserve current playback")

        start = len(statuses)
        response = call(group, PlayEmojiGroup.Request(emotion_ids=[1, 90], mode=1, priority=21))
        assert response.success
        wait(lambda: any(s.e_id == 1 and s.status == 2 for s in statuses[start:]), "group first item")
        wait(lambda: any(s.e_id == 90 and s.status == 2 for s in statuses[start:]), "group second item")
        order = []
        for status in statuses[start:]:
            if status.status == 2 and (not order or order[-1] != status.e_id):
                order.append(status.e_id)
        assert order[:2] == [1, 90], order
        assert len(statuses[-1].e_path_list) == 2
        for status in statuses[start:]:
            assert 0 <= status.time_to_end_ms <= (1000 if status.e_id == 1 else 3000)
        report["checks"].append("requested once group starts in order with per-item remaining time")

        start = len(statuses)
        assert call(group, PlayEmojiGroup.Request(emotion_ids=[40, 50], mode=2, priority=21)).success
        def loop_order():
            order = []
            for status in statuses[start:]:
                if status.e_id in (40, 50) and (not order or order[-1] != status.e_id):
                    order.append(status.e_id)
            return order[:3] == [40, 50, 40]
        wait(loop_order, "loop wraps", 7)
        report["checks"].append("loop group")

        for emotion_id in IDS:
            previous = statuses[-1].header.sequence
            assert play(emotion_id, 30).success
            wait(lambda: statuses[-1].header.sequence > previous
                 and statuses[-1].e_id == emotion_id and statuses[-1].status == 2,
                 f"status {emotion_id}")
            observation = {"id": emotion_id, "trace_id": statuses[-1].trace_id}
            if args.verify_rendering:
                count = len(images)
                wait(lambda: len(images) >= count + 2, f"fresh image {emotion_id}", 5)
                image = images[-1]
                assert (image.width, image.height, image.encoding, image.step) == (256, 160, "rgba8", 1024)
                pixels = bytes(image.data)
                assert len(pixels) == 256 * 160 * 4
                assert all(pixels[i] == 255 for i in range(3, len(pixels), 4))
                assert len(set(pixels)) > 20
                (args.output / f"ros-emoji-{emotion_id}.rgba").write_bytes(pixels)
                observation["sha256"] = hashlib.sha256(pixels).hexdigest()
                images[:] = images[-2:]
            report["expressions"].append(observation)
            print(f"PASS expression {emotion_id}", flush=True)
        assert not any(status.status == 4 for status in statuses)
        assert statuses[-1].display_type == 4
        assert statuses[-1].e_path.startswith("procedural://")
        report["checks"].append("all 28 IDs via standard services and status")

        original = statuses[-1].trace_id
        assert not play(90, 29).success
        wait(lambda: statuses[-1].trace_id == original and statuses[-1].e_id == 220,
             "rejection preserves current expression")
        start = len(statuses)
        wait(lambda: len(statuses) >= start + 2, "standard running heartbeats", 4)
        assert all(status.status == 2 and status.trace_id == original for status in statuses[start:])
        if not args.verify_rendering:
            first, second = statuses[start:start + 2]
            interval = (second.header.stamp.sec - first.header.stamp.sec +
                        (second.header.stamp.nanosec - first.header.stamp.nanosec) * 1e-9)
            report["running_heartbeat_interval_seconds"] = interval
            assert .9 <= interval <= 1.15, interval
        report["checks"].append("running heartbeats and lower-priority service rejection")

        # Return to a normal low-priority expression; no permanent high-priority test loop.
        assert play(10, 30, 1).success
        wait(lambda: statuses[-1].e_id == 10 and statuses[-1].status == 2,
             "restore normal expression")
        publishers = node.get_publishers_info_by_topic("/face_ui_proxy/status")
        assert len(publishers) == 1
        assert publishers[0].qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT
        assert publishers[0].qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
        report["dds_publisher"] = {"reliability": "BEST_EFFORT", "durability": "TRANSIENT_LOCAL"}
        report["passed"] = True
        print("PASS AimDK screen services, topics, rendering and playback rules.", flush=True)
    finally:
        report["responses"] = events
        if statuses:
            final = statuses[-1]
            report["last_status"] = {
                "id": final.e_id, "status": final.status, "trace_id": final.trace_id,
                "remaining_ms": final.time_to_end_ms, "sequence": final.header.sequence
            }
        report["status_count"] = len(statuses)
        (args.output / "result.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
