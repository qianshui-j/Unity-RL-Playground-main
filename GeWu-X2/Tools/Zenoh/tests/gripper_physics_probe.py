"""Drive the production hand HAL against the actual OmniPicker physics fixture."""
import argparse
from datetime import datetime, timezone
import gzip
import json
import math
import os
from pathlib import Path
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from aimdk_msgs.msg import HandCommand, HandCommandArray, HandStateArray
from fixture_snapshot import FixtureSnapshot


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fixture-directory", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--windows-bridge", action="store_true")
    parser.add_argument("--stop-after", choices=("hold", "matrix"), default="matrix")
    args = parser.parse_args()
    if os.environ.get("ROS_DOMAIN_ID") not in ("193", "194"):
        raise RuntimeError("Use a separate physics fixture in domain 193 or 194.")
    configuration = "cyclonedds-windows.xml" if args.windows_bridge else "cyclonedds.xml"
    os.environ["CYCLONEDDS_URI"] = str(
        Path(__file__).resolve().parents[3] / "Assets/StreamingAssets/ZenohBridge" / configuration)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.fixture_directory.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node("aimdk_omnipicker_physics_probe")
    latest, packets, request_id = None, [], int(time.monotonic() * 1000) % 1_000_000_000
    report = {
        "passed": False, "fixture": "actual_scene_omnipicker_physx",
        "control_interface": "/aima/hal/joint/hand/command",
        "feedback_interface": "/aima/hal/joint/hand/state",
        "fixture_controls_are_environment_only": True, "full_delivery_evaluated": False,
        "checks": [], "started_at": datetime.now(timezone.utc).isoformat(),
    }
    trace = gzip.open(args.output.with_suffix(".packets.jsonl.gz"), "wt", encoding="utf-8", compresslevel=1)
    snapshots = FixtureSnapshot(args.fixture_directory)
    qos = QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)

    def receive(message):
        nonlocal latest
        latest = message
        values = []
        for side in ("left", "right"):
            hand_type = getattr(message, side + "_hand_type").value
            hands = getattr(message, side + "_hands")
            if hand_type == 2:
                assert len(hands) == 1
                hand = hands[0]
                assert all(math.isfinite(value) and 0 <= value <= 1
                           for value in (hand.position, hand.velocity, hand.effort))
                assert hand.state in (0, 1, 2, 3)
                values.append({"type": hand_type, "position": hand.position, "velocity": hand.velocity,
                               "effort": hand.effort, "state": hand.state})
            else:
                values.append({"type": hand_type})
        packet = {"received": time.monotonic(), "sequence": message.header.sequence,
                  "meas_sec": message.header.meas_stamp.sec, "meas_nanosec": message.header.meas_stamp.nanosec,
                  "hands": values}
        packets.append(packet)
        trace.write(json.dumps(packet) + "\n")

    node.create_subscription(HandStateArray, "/aima/hal/joint/hand/state", receive, qos)
    publisher = node.create_publisher(HandCommandArray, "/aima/hal/joint/hand/command", qos)

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.01)

    def wait(predicate, label, seconds=10):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.01)
            if predicate():
                return
        raise TimeoutError(label)

    def physical():
        return snapshots.read()

    def fixture(operation, side="both", value=0):
        nonlocal request_id
        request_id += 1
        temporary = args.fixture_directory / "command.pending"
        temporary.write_text(json.dumps({"request_id": request_id, "operation": operation,
                                         "side": side, "value": value}), encoding="utf-8")
        os.replace(temporary, args.fixture_directory / "command.json")
        wait(lambda: snapshots.matches(lambda value: value["completed_request"] == request_id),
             "fixture acknowledgement: " + operation)
        result = physical()
        assert result["operation_success"], result
        return result

    def command(position, side="both", effort=1):
        message = HandCommandArray()
        for name in ("left", "right"):
            enabled = side == "both" or side == name
            getattr(message, name + "_hand_type").value = 2 if enabled else 0
            if enabled:
                setattr(message, name + "_hands", [
                    HandCommand(position=float(position), velocity=1., acceleration=1.,
                                deceleration=1., effort=float(effort))])
        publisher.publish(message)

    def hand(side):
        if latest is None or getattr(latest, side + "_hand_type").value != 2:
            return None
        values = getattr(latest, side + "_hands")
        return values[0] if values else None

    def opened(side):
        value = hand(side)
        return value is not None and value.position > .95 and value.state == 0

    def check(name):
        report["checks"].append({"name": name, "physics": physical(),
                                 "last_packet": packets[-1] if packets else None})
        print("PASS", name, flush=True)

    try:
        wait(lambda: physical() is not None and publisher.get_subscription_count() > 0,
             "fixture and HAL transport ready", 60)
        fixture("reset")
        wait(lambda: hand("left") is not None and hand("right") is not None, "valid hand feedback")
        fixture("empty")
        command(1)
        wait(lambda: opened("left") and opened("right"), "both physically open")
        check("empty_open_reached")
        before = len(packets)
        command(0)
        wait(lambda: any(any(value.get("state") == 1 for value in packet["hands"])
                         for packet in packets[before:]), "measured motion")
        wait(lambda: all(hand(side) is not None and hand(side).position < .05
                         and hand(side).state == 0 for side in ("left", "right")),
             "empty physical closure", 12)
        check("empty_close_motion_and_reached")
        command(1)
        wait(lambda: opened("left") and opened("right"), "open before arrangement")
        fixture("arrange")
        spin(.5)
        command(0)
        wait(lambda: all(hand(side) is not None and hand(side).state == 2
                         and hand(side).effort >= .05 for side in ("left", "right")),
             "real object stall with drive load", 12)
        wait(lambda: physical() is not None and all(
            side["has_grip"] and side["observed_body_id"] == side["object_id"]
            and all(count > 0 for count in side["contacts"]) for side in physical()["sides"]),
             "actual bilateral contacts identify each body")
        check("bilateral_contact_and_loaded_stall")
        initial_heights = [side["object_position"]["y"] for side in physical()["sides"]]
        fixture("lower_support")
        spin(1.2)
        holding = physical()
        assert holding["anchor_immovable"] and abs(holding["articulation_root_position"]["y"] - 1) < .001, holding
        assert all(abs(side["object_position"]["y"] - initial_heights[index]) < .015
                   and side["object_position"]["y"] - side["support_y"] > .12
                   and side["gripper_contacts"] > 0 and side["support_contacts"] == side["floor_contacts"] == 0
                   for index, side in enumerate(holding["sides"])), holding
        check("gravity_supported_by_actual_gripper_friction")
        if args.stop_after == "hold":
            report["passed"] = True
            return
        for _ in range(5):
            command(0)
            spin(.05)
        assert hand("left").state != 3 and hand("right").state != 3
        check("repeated_closing_input_preserves_real_grip")
        fixture("time_scale", value=0)
        spin(.2)
        measured = (latest.header.meas_stamp.sec, latest.header.meas_stamp.nanosec)
        spin(.8)
        assert measured == (latest.header.meas_stamp.sec, latest.header.meas_stamp.nanosec)
        assert hand("left").state != 3 and hand("right").state != 3
        fixture("time_scale", value=1)
        wait(lambda: measured != (latest.header.meas_stamp.sec, latest.header.meas_stamp.nanosec),
             "fresh physical sample after resume")
        check("pause_repeats_old_sample_without_fabricating_drop")
        command(1, "left")
        wait(lambda: opened("left"), "left commanded release")
        wait(lambda: physical()["sides"][0]["object_position"]["y"] < initial_heights[0] - .08,
             "left object falls naturally")
        assert hand("left").state != 3
        assert abs(physical()["sides"][1]["object_position"]["y"] - initial_heights[1]) < .015
        check("commanded_left_release_does_not_drop_or_release_right")
        fixture("slippery", "right")
        wait(lambda: physical()["sides"][1]["object_position"]["y"] < initial_heights[1] - .08,
             "right object slips under gravity", 12)
        wait(lambda: hand("right") is not None and hand("right").state == 3,
             "persistent actual contact loss reports dropped")
        wait(lambda: physical()["sides"][1]["dropped"], "independent snapshot witnesses the drop latch")
        check("actual_slip_reports_drop_after_prior_grip")
        fixture("disable_sensor", "right")
        wait(lambda: latest.right_hand_type.value == 255
             and physical()["sides"][1]["hand_type"] == 255
             and not physical()["sides"][1]["dropped"], "invalid feedback while sensor disabled")
        assert latest.left_hand_type.value == 2
        fixture("enable_sensor", "right")
        wait(lambda: hand("right") is not None and hand("right").state != 3, "sensor recovery")
        check("sensor_failure_and_recovery_are_distinct_from_drop")
        fixture("reset")
        command(1)
        wait(lambda: opened("left") and opened("right"), "actual opening after reset")
        assert all(not side["has_grip"] and not side["dropped"] for side in physical()["sides"])
        check("reset_discards_contact_and_drop_evidence")
        report["passed"] = True
    except Exception as error:
        report["error"] = repr(error)
        raise
    finally:
        report["ended_at"] = datetime.now(timezone.utc).isoformat()
        report["received_packets"] = len(packets)
        report["last_physics"] = physical()
        trace.close()
        args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
