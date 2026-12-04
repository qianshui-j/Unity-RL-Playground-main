"""AimDK-only client: verify Unity control without SDK, task or adapter nodes."""
import argparse
import copy
from datetime import datetime, timezone
import importlib.util
import json
import math
import os
from pathlib import Path
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from aimdk_msgs.msg import (
    HandCommand, HandCommandArray, HandStateArray, McCommonState,
    McLocomotionVelocity, UpperBodyCommandArray,
)
from aimdk_msgs.srv import (
    GetAllJointState, GetCurrentInputSource, GetHandType, GetMcAction,
    SetMcAction, SetMcInputSource,
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--windows-bridge", action="store_true")
    parser.add_argument("--phase", choices=("driven", "passive", "damping", "observe"), default="driven")
    parser.add_argument("--rate-seconds", type=float, default=5,
                        help="Observe 1–120 seconds; report every complete five-second rate window.")
    args = parser.parse_args()
    if not math.isfinite(args.rate_seconds) or not 1 <= args.rate_seconds <= 120:
        parser.error("--rate-seconds must be between 1 and 120")
    assert os.environ.get("ROS_DOMAIN_ID") in ("191", "192"), "Isolated simulator domains only"
    for package in ("x2_sim_adapter", "eldercare_delivery", "x2_arm"):
        assert importlib.util.find_spec(package) is None, f"Unexpected runtime dependency: {package}"
    configuration = "cyclonedds-windows.xml" if args.windows_bridge else "cyclonedds.xml"
    os.environ["CYCLONEDDS_URI"] = str(
        Path(__file__).resolve().parents[3] / "Assets/StreamingAssets/ZenohBridge" / configuration)
    rclpy.init()
    node = rclpy.create_node("aimdk_only_control_probe")
    latest, received, samples, clients = {}, {}, {"state": [], "hand": []}, {}
    hand_measurements = []
    hand_packets = []
    report = dict(passed=False, phase=args.phase, interface_only_environment=True,
                  full_task_evaluated=False, checks=[], state_transitions=[],
                  started_at=datetime.now(timezone.utc).isoformat())
    standing_observation = False
    qos = QoSProfile(depth=64, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)

    def store(key, value):
        latest[key] = value
        received[key] = time.monotonic()
        samples[key].append(received[key])
        if key == "hand":
            stamp = value.header.meas_stamp
            hand_measurements.append((stamp.sec, stamp.nanosec))
            sent = value.header.stamp
            hand_packets.append({
                "received_monotonic": received[key], "sequence": value.header.sequence,
                "sent_nanoseconds": sent.sec * 1_000_000_000 + sent.nanosec,
                "measured_nanoseconds": stamp.sec * 1_000_000_000 + stamp.nanosec,
            })
        if key == "state":
            observation = dict(mode=value.action_info.action_desc, posture=value.body_status.value,
                               fsm=value.fsm_state.current_state)
            previous = report["state_transitions"][-1] if report["state_transitions"] else None
            if previous is None or any(previous[name] != field for name, field in observation.items()):
                report["state_transitions"].append(dict(
                    observation, at=datetime.now(timezone.utc).isoformat()))
            if standing_observation:
                assert observation["mode"] == "STAND_DEFAULT" and observation["posture"] == 1, observation

    node.create_subscription(McCommonState, "/aima/mc/common/state",
                             lambda message: store("state", message), qos)
    node.create_subscription(HandStateArray, "/aima/hal/joint/hand/state",
                             lambda message: store("hand", message), qos)
    upper = node.create_publisher(UpperBodyCommandArray, "/mc/upper_body_command", qos)
    hands = node.create_publisher(HandCommandArray, "/aima/hal/joint/hand/command", qos)
    velocity = node.create_publisher(McLocomotionVelocity, "/aima/mc/locomotion/velocity", qos)
    types = {cls.__name__: cls for cls in (
        GetAllJointState, GetCurrentInputSource, GetHandType, GetMcAction, SetMcAction, SetMcInputSource)}

    def wait(predicate, timeout=15):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.01)
            if predicate():
                return
        raise TimeoutError("Condition did not become true")

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.01)

    def rpc(name, request=None):
        if name not in clients:
            clients[name] = node.create_client(types[name], "/aimdk_5Fmsgs/srv/" + name)
        client = clients[name]
        wait(client.service_is_ready, 30)
        future = client.call_async(request if request is not None else types[name].Request())
        wait(future.done, 10)
        response = future.result()
        assert response is not None, name
        return response

    def mode(value, expected=0, source="sdk_control_probe"):
        request = SetMcAction.Request()
        request.source = source
        request.command.action_desc = value
        result = rpc("SetMcAction", request)
        assert result.response.header.code == expected, (value, result.response)
        assert result.response.status.value == (1 if expected == 0 else 2)
        return result

    def select_mode(value):
        deadline = time.monotonic() + 10
        while True:
            request = SetMcAction.Request()
            request.source = "sdk_control_probe"
            request.command.action_desc = value
            response = rpc("SetMcAction", request)
            if response.response.header.code == 0:
                assert response.response.status.value == 1
                return
            if response.response.header.code not in (7, 8) or time.monotonic() >= deadline:
                raise AssertionError((value, response.response))
            spin(.1)

    def configure(action, name, priority=20, timeout=600, success=True):
        request = SetMcInputSource.Request()
        request.action.value = action
        request.input_source.name = name
        request.input_source.priority = priority
        request.input_source.timeout = timeout
        response = rpc("SetMcInputSource", request)
        assert (response.response.header.code == 0) is success, (action, name, response)

    def stamp():
        value = copy.deepcopy(latest["state"].header.stamp)
        seconds = value.sec + value.nanosec * 1e-9 + time.monotonic() - received["state"]
        value.sec = int(seconds)
        value.nanosec = int((seconds - value.sec) * 1e9)
        return value

    def send_velocity(source, angular):
        message = McLocomotionVelocity()
        message.header.stamp = stamp()
        message.source = source
        message.angular_velocity = float(angular)
        velocity.publish(message)
        spin(.15)

    def selected():
        response = rpc("GetCurrentInputSource")
        assert response.response.header.code == 0
        return response.input_source.name

    def joints():
        response = rpc("GetAllJointState")
        groups = (response.head_joints, response.arm_joints, response.waist_joints, response.leg_joints)
        assert [len(group) for group in groups] == [2, 14, 3, 12]
        for group in groups:
            for joint in group:
                assert joint.error_code == 0, joint
                assert all(math.isfinite(value) for value in (joint.position, joint.velocity, joint.effort)), joint
        return response

    def stream(message, seconds=2, timestamp="zero"):
        deadline = time.monotonic() + seconds
        next_send = time.monotonic()
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.005)
            if time.monotonic() < next_send:
                continue
            next_send += .02
            if timestamp != "zero":
                message.header.stamp = stamp()
                message.header.stamp.sec += {"fresh": 0, "stale": -2, "future": 2}[timestamp]
            upper.publish(message)

    def check(name, **values):
        report["checks"].append(dict(name=name, **values))
        print("PASS", name, flush=True)

    try:
        wait(lambda: "state" in latest and "hand" in latest, 60)
        wait(lambda: upper.get_subscription_count() > 0 and hands.get_subscription_count() > 0
             and velocity.get_subscription_count() > 0, 30)
        assert "x2_sim_robot_hal" not in node.get_node_names()
        hand_types = rpc("GetHandType")
        assert hand_types.left_hands_type.value == hand_types.right_hands_type.value == 2
        assert hand_types.reponse.status.value == 0  # Official unused field, not a success gate.
        initial = joints()
        check("native_services_and_real_claw_hardware")
        if args.phase in ("passive", "damping"):
            requested = "PASSIVE_DEFAULT" if args.phase == "passive" else "DAMPING_DEFAULT"
            select_mode(requested)
            spin(.3)
            assert rpc("GetMcAction").info.action_desc == requested
            observed = joints()
            efforts = [abs(joint.effort) for group in (
                observed.head_joints, observed.arm_joints, observed.waist_joints, observed.leg_joints)
                       for joint in group]
            if args.phase == "passive":
                assert max(efforts) <= 1e-4, efforts
            check("physical_safe_mode", mode=requested, maximum_body_drive_effort=max(efforts))
        elif args.phase == "driven":
            mode("STAND_DEFAULT", expected=2, source="")
            mode("NOT_A_ROBOT_MODE", expected=3)
            select_mode("JOINT_DEFAULT")
            assert rpc("GetMcAction").info.action_desc == "JOINT_DEFAULT"
            select_mode("STAND_DEFAULT")
            check("mode_validation_and_joint_standing")

            assert selected() == ""
            for name in ("linkswarm", "rc", "app_proxy", "vr", "interaction", "pnc"):
                configure(1001, name, success=False)
            configure(1001, "sdk_invalid", priority=101, success=False)
            configure(1001, "sdk_invalid", timeout=0, success=False)
            for name, priority in (("sdk_probe_low", 20), ("sdk_probe_peer", 20), ("sdk_probe_high", 80)):
                configure(1001, name, priority)
            configure(1001, "sdk_probe_low", success=False)
            send_velocity("sdk_probe_low", 0)
            assert selected() == ""
            send_velocity("sdk_probe_low", .02)
            assert selected() == "sdk_probe_low"
            send_velocity("sdk_probe_peer", .02)
            assert selected() == "sdk_probe_low"
            send_velocity("sdk_probe_high", .02)
            assert selected() == "sdk_probe_high"
            send_velocity("sdk_probe_low", 0)
            assert selected() == "sdk_probe_high"
            spin(.7)
            assert selected() == "sdk_probe_high"
            send_velocity("sdk_probe_low", .02)
            assert selected() == "sdk_probe_low"
            configure(2002, "sdk_probe_low")
            send_velocity("sdk_probe_low", .02)
            assert selected() == ""
            configure(1002, "sdk_probe_low", priority=25)
            configure(2001, "sdk_probe_low")
            send_velocity("sdk_probe_low", .02)
            assert selected() == "sdk_probe_low"
            send_velocity("sdk_probe_low", 0)
            configure(1003, "sdk_probe_low")
            assert selected() == ""
            spin(1)
            check("source_priority_zero_timeout_modify_disable_enable_delete")

            select_mode("HEAD_ONLY")
            before = joints()
            command = UpperBodyCommandArray()
            command.source = "unregistered_upper_body_example"
            command.arm_pos = [joint.position for joint in before.arm_joints]
            command.head_pos = [.10, 0.]
            stream(command)
            after = joints()
            assert after.head_joints[0].position > before.head_joints[0].position + .025, after.head_joints
            assert abs(after.head_joints[0].position - .10) < .045
            check("head_only_physical_motion", before=before.head_joints[0].position,
                  after=after.head_joints[0].position)
            command.head_pos = [0., 0.]
            stream(command)
            select_mode("STAND_DEFAULT")
            select_mode("UPPERBODY_REMOTE_SPLIT")
            before = joints()
            command.arm_pos = [joint.position for joint in before.arm_joints]
            command.hand_sub_mode = 1
            command.hand_pos = [latest["hand"].left_hands[0].position, latest["hand"].right_hands[0].position]
            command.head_pos = [.20, .20]  # Ignored in upper-body mode.
            baseline = command.arm_pos[11]
            command.arm_pos[11] = baseline + .12
            stream(command, .6, "stale")
            assert abs(joints().arm_joints[11].position - baseline) < .045
            stream(command, .6, "future")
            assert abs(joints().arm_joints[11].position - baseline) < .045
            stream(command, 2, "fresh")
            after = joints()
            report["upper_feedback"] = dict(
                head_before=[joint.position for joint in before.head_joints],
                head_after=[joint.position for joint in after.head_joints])
            assert after.arm_joints[11].position - baseline > .03, after.arm_joints[11]
            assert abs(after.head_joints[0].position - before.head_joints[0].position) < .04, after.head_joints
            check("upper_body_timestamp_and_real_arm_feedback", before=baseline,
                  after=after.arm_joints[11].position)
            command.arm_pos[11] = baseline
            command.header.stamp.sec = command.header.stamp.nanosec = 0
            stream(command)
            send_velocity("sdk_probe_high", .02)
            assert selected() == "sdk_probe_high"
            assert rpc("GetMcAction").info.action_desc == "UPPERBODY_REMOTE_SPLIT"
            send_velocity("sdk_probe_high", 0)
            check("upper_body_keeps_locomotion_management")
            select_mode("STAND_DEFAULT")

            hand = HandCommandArray()
            hand.left_hand_type.value = 0
            hand.right_hand_type.value = 2
            unchanged_left = latest["hand"].left_hands[0].position
            hand.left_hands = [HandCommand(position=1., velocity=1., acceleration=1., deceleration=1., effort=1.)]
            hand.right_hands = [HandCommand(name="ignored_debug_name", position=.6, velocity=1.,
                                           acceleration=1., deceleration=1., effort=1.)]
            hands.publish(hand)
            wait(lambda: abs(latest["hand"].right_hands[0].position - .6) < .06, 5)
            assert abs(latest["hand"].left_hands[0].position - unchanged_left) < .04
            assert latest["hand"].right_hands[0].name == "claw"
            hand.right_hands[0].position = .2
            hand.right_hands[0].effort = 20.
            hands.publish(hand)
            spin(.5)
            assert abs(latest["hand"].right_hands[0].position - .6) < .06
            state = latest["hand"].right_hands[0]
            assert 0 <= state.velocity <= 1 and 0 <= state.effort <= 1
            assert len(latest["hand"].right_touch_sensors.palm_touch_data) == 36
            check("claw_normalization_names_ignored_and_independent_sides")
            hand.right_hands[0].position = 1.
            hand.right_hands[0].effort = 1.
            hands.publish(hand)
            wait(lambda: latest["hand"].right_hands[0].position > .94, 5)
            configure(1003, "sdk_probe_peer")
            configure(1003, "sdk_probe_high")
            select_mode("STAND_DEFAULT")
            spin(1)
            standing_observation = True
            spin(15)
            standing_observation = False
            check("standing_after_control_handover", seconds=15)

        report["session_rates_hz"] = {
            key: (len(times) - 1) / (times[-1] - times[0])
            for key, times in samples.items() if len(times) > 1
        }
        counts = {key: len(times) for key, times in samples.items()}
        began = time.monotonic()
        spin(args.rate_seconds)
        elapsed = time.monotonic() - began
        report["rates_hz"] = {key: (len(times) - counts[key]) / elapsed for key, times in samples.items()}
        assert report["rates_hz"].get("state", 0) > 0, report["rates_hz"]
        measurements = hand_measurements[counts["hand"]:]
        receipts = samples["hand"][counts["hand"]:]
        distinct = set(measurements)
        packets = hand_packets[counts["hand"]:]
        report["hand_packet_trace"] = packets
        report["hand_sampling"] = {
            "packets": len(measurements),
            "unique_meas_stamps": len(distinct),
            "unique_physical_samples_hz": len(distinct) / elapsed,
            "repeated_sample_packets": len(measurements) - len(distinct),
            "max_receive_gap_seconds": max(
                (second - first for first, second in zip(receipts, receipts[1:])), default=0),
            "measurement_time_regressions": sum(
                second < first for first, second in zip(measurements, measurements[1:])),
            "max_sender_gap_seconds": max(
                ((second["sent_nanoseconds"] - first["sent_nanoseconds"]) / 1e9
                 for first, second in zip(packets, packets[1:])), default=0),
        }
        report["hand_rate_windows"] = [
            {"start_seconds": index * 5,
             "rate_hz": sum(began + index * 5 <= at < began + (index + 1) * 5 for at in receipts) / 5}
            for index in range(int(args.rate_seconds // 5))
        ]
        assert 192 <= report["rates_hz"].get("hand", 0) <= 208, report["rates_hz"]
        assert all(192 <= window["rate_hz"] <= 208 for window in report["hand_rate_windows"]), report["hand_rate_windows"]
        assert report["hand_sampling"]["measurement_time_regressions"] == 0, report["hand_sampling"]
        report["dds_publishers"] = {}
        for topic in ("/aima/mc/common/state", "/aima/hal/joint/hand/state"):
            publishers = node.get_publishers_info_by_topic(topic)
            assert publishers
            report["dds_publishers"][topic] = [
                dict(reliability=info.qos_profile.reliability.name,
                     durability=info.qos_profile.durability.name) for info in publishers]
            assert all(info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for info in publishers)
            assert all(info.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT for info in publishers)
        report["dds_subscribers"] = {}
        for topic in ("/mc/upper_body_command", "/aima/hal/joint/hand/command"):
            subscribers = node.get_subscriptions_info_by_topic(topic)
            assert subscribers
            report["dds_subscribers"][topic] = [
                dict(reliability=info.qos_profile.reliability.name,
                     durability=info.qos_profile.durability.name) for info in subscribers]
            assert all(info.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT
                       and info.qos_profile.durability == DurabilityPolicy.VOLATILE
                       for info in subscribers)
        report["passed"] = True
    except Exception as error:
        report["error"] = repr(error)
        raise
    finally:
        report["ended_at"] = datetime.now(timezone.utc).isoformat()
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2) + "\n")
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
