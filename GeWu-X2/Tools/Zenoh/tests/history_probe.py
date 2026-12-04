"""Measure current bridge late-reader behavior after witnessed AIMDK events."""
import argparse
import json
import os
from pathlib import Path
import time
import uuid

import rclpy
from aimdk_msgs.msg import AudioPlayback, FaceEmojiStatus, FocusResponse, PlayStateChange
from aimdk_msgs.srv import AbandonAudioFocus, PlayEmoji, RequestAudioFocus
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--windows-bridge", action="store_true")
    args = parser.parse_args()
    if os.environ.get("ROS_DOMAIN_ID") not in ("191", "192", "193", "194"):
        raise RuntimeError("Use a dedicated test Player in domain 191–194.")
    configuration = "cyclonedds-windows.xml" if args.windows_bridge else "cyclonedds.xml"
    os.environ["CYCLONEDDS_URI"] = str(
        Path(__file__).resolve().parents[3] / "Assets/StreamingAssets/ZenohBridge" / configuration)
    rclpy.init()
    node = rclpy.create_node("x02_aimdk_history_probe")
    package = "qos_probe_" + uuid.uuid4().hex
    replacement = package + "_replacement"
    report = {"event_generation_passed": False, "late_history": {}, "observation_seconds": 8}
    reliable = QoSProfile(depth=16, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    best_effort = QoSProfile(depth=16, reliability=ReliabilityPolicy.BEST_EFFORT,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
    screen, audio, focus_events = [], [], []
    early = [
        node.create_subscription(FaceEmojiStatus, "/face_ui_proxy/status", screen.append, best_effort),
        node.create_subscription(PlayStateChange, "/aima/hal/audio/play_state", audio.append, best_effort),
        node.create_subscription(FocusResponse, "/aima/hal/audio/focus_response", focus_events.append, reliable),
    ]
    prefix = "/aimdk_5Fmsgs/srv/"
    focus = node.create_client(RequestAudioFocus, prefix + "RequestAudioFocus")
    abandon = node.create_client(AbandonAudioFocus, prefix + "AbandonAudioFocus")
    play = node.create_client(PlayEmoji, prefix + "PlayEmoji")
    pcm = node.create_publisher(AudioPlayback, "/aima/hal/audio/playback", 10)

    def wait(predicate, label, seconds=30):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if predicate():
                return
        raise TimeoutError(label)

    def call(client, request):
        wait(client.service_is_ready, "service discovery")
        future = client.call_async(request)
        wait(future.done, "service response")
        return future.result()

    def request_focus(name):
        request = RequestAudioFocus.Request()
        request.focus_requester.pkg_name = name
        request.focus_requester.priority = 1
        response = call(focus, request)
        assert response.reponse.status.value == 1 and response.focus_response.focus_gain

    try:
        wait(lambda: all(node.count_publishers(topic) == 1 for topic in
                         ("/face_ui_proxy/status", "/aima/hal/audio/play_state",
                          "/aima/hal/audio/focus_response")), "publishers discovered")
        wait(lambda: pcm.get_subscription_count() == 1, "reliable playback subscriber")
        request_focus(package)
        packet = AudioPlayback()
        packet.pkg_name = package
        packet.info.channels = 1
        packet.info.sample_rate = 16000
        packet.data.data = bytes(32000)
        pcm.publish(packet)
        ending = AudioPlayback()
        ending.pkg_name = package
        pcm.publish(ending)
        wait(lambda: any(message.pkg_name == package and message.state.value == 1 for message in audio),
             "live PCM playing event")
        wait(lambda: any(message.pkg_name == package and message.state.value == 2 for message in audio),
             "live PCM stopped event")
        request_focus(replacement)
        wait(lambda: any(message.pkg_name == package and not message.focus_gain for message in focus_events),
             "live focus preemption event")
        previous_sequence = max((message.header.sequence for message in screen), default=-1)
        response = call(play, PlayEmoji.Request(emotion_id=1, mode=1, priority=100))
        assert response.success, response.message
        wait(lambda: any(message.e_id == 1 and message.status == 2
                         and message.header.sequence > previous_sequence for message in screen),
             "live screen running event")
        # FINISHED is an optional simulator event; current firmware primarily
        # emits RUNNING. Observe the once animation without requiring FINISHED.
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        completed = next(message for message in reversed(screen)
                         if message.e_id == 1 and message.header.sequence > previous_sequence)
        report["screen_trace"] = completed.trace_id
        report["screen_optional_finished_observed"] = completed.status == 3
        report["audio_package"] = package
        report["event_generation_passed"] = True
        for subscription in early:
            node.destroy_subscription(subscription)
        late_screen, late_audio, late_focus = [], [], []
        node.create_subscription(FaceEmojiStatus, "/face_ui_proxy/status", late_screen.append, best_effort)
        node.create_subscription(PlayStateChange, "/aima/hal/audio/play_state", late_audio.append, best_effort)
        node.create_subscription(FocusResponse, "/aima/hal/audio/focus_response", late_focus.append, reliable)
        deadline = time.monotonic() + report["observation_seconds"]
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        report["late_history"] = {
            "screen_best_effort": any(message.trace_id == completed.trace_id
                                      and message.header.sequence <= completed.header.sequence
                                      for message in late_screen),
            "audio_best_effort": any(message.pkg_name == package and message.state.value == 2
                                     for message in late_audio),
            "focus_reliable": any(message.pkg_name == package and not message.focus_gain
                                   for message in late_focus),
        }
        report["received_counts"] = {
            "screen": len(late_screen), "audio": len(late_audio), "focus": len(late_focus)}
        assert report["late_history"]["focus_reliable"], "Reliable transient-local cache was not replayed."
        print(json.dumps(report, ensure_ascii=False), flush=True)
    finally:
        try:
            if abandon.service_is_ready():
                for name in (package, replacement):
                    request = AbandonAudioFocus.Request()
                    request.focus_requester.pkg_name = name
                    request.focus_requester.priority = 1
                    call(abandon, request)
        finally:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
