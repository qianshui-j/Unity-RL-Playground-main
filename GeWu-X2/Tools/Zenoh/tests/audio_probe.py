"""Verify AIMDK audio protocols and report actual microphone/TTS capabilities."""
import argparse
import json
import math
import os
from pathlib import Path
import struct
import time
import uuid

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from aimdk_msgs.msg import AudioCapture, AudioPlayback, FocusResponse, PlayStateChange, ProcessedAudioOutput
from aimdk_msgs.srv import (
    AbandonAudioFocus, GetMicSourceRequest, GetMute, GetVolume, PlayAudioFile,
    PlayTts, RequestAudioFocus, SetMicSourceRequest, SetMute, SetVolume, StopAudioPlay,
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--windows-bridge", action="store_true")
    parser.add_argument("--tts-text", default="")
    parser.add_argument("--expect-tts-unavailable", action="store_true")
    parser.add_argument("--audio-file", help="A 16kHz mono S16LE PCM file on the Player host.")
    args = parser.parse_args()
    if os.environ.get("ROS_DOMAIN_ID") not in ("191", "192", "193", "194"):
        raise RuntimeError("Use a dedicated test Player in domain 191–194.")
    configuration = "cyclonedds-windows.xml" if args.windows_bridge else "cyclonedds.xml"
    os.environ["CYCLONEDDS_URI"] = str(
        Path(__file__).resolve().parents[3] / "Assets/StreamingAssets/ZenohBridge" / configuration)
    rclpy.init()
    node = rclpy.create_node("aimdk_audio_probe")
    report = {"passed": False, "standard_interfaces_only": True,
              "audible_output_verified": False, "checks": [], "playback_events": []}
    clients, states, notifications, captures, vad = {}, [], [], [], []
    package = "aimdk_audio_probe_" + uuid.uuid4().hex
    replacement = package + "_replacement"
    prefix = "/aimdk_5Fmsgs/srv/"
    types = {kind.__name__: kind for kind in (
        AbandonAudioFocus, GetMicSourceRequest, GetMute, GetVolume, PlayAudioFile,
        PlayTts, RequestAudioFocus, SetMicSourceRequest, SetMute, SetVolume, StopAudioPlay)}
    best = QoSProfile(depth=128, reliability=ReliabilityPolicy.BEST_EFFORT,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)
    reliable = QoSProfile(depth=16, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    began = time.monotonic()

    def playback_state(message):
        states.append(message)
        report["playback_events"].append({
            "package": message.pkg_name, "state": message.state.value,
            "received_seconds": time.monotonic() - began})

    node.create_subscription(PlayStateChange, "/aima/hal/audio/play_state", playback_state, best)
    node.create_subscription(FocusResponse, "/aima/hal/audio/focus_response", notifications.append, reliable)
    node.create_subscription(AudioCapture, "/aima/hal/audio/capture",
                             lambda message: captures.append((time.monotonic(), message)), 128)
    node.create_subscription(ProcessedAudioOutput, "/agent/process_audio_output", vad.append, best)
    pcm = node.create_publisher(AudioPlayback, "/aima/hal/audio/playback", 16)
    original_volume = original_mute = None

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.01)

    def wait(predicate, label, seconds=30):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.01)
            if predicate():
                return
        raise TimeoutError(label)

    def call(name, request=None):
        kind = types[name]
        if name not in clients:
            clients[name] = node.create_client(kind, prefix + name)
        client = clients[name]
        wait(client.service_is_ready, name + " discovery")
        future = client.call_async(request if request is not None else kind.Request())
        wait(future.done, name + " response")
        response = future.result()
        assert response is not None, name
        return response

    def focus(name, priority):
        request = RequestAudioFocus.Request()
        request.focus_requester.pkg_name = name
        request.focus_requester.priority = priority
        response = call("RequestAudioFocus", request)
        assert response.reponse.status.value == 1
        return response.focus_response.focus_gain

    def abandon(name, priority):
        request = AbandonAudioFocus.Request()
        request.focus_requester.pkg_name = name
        request.focus_requester.priority = priority
        return call("AbandonAudioFocus", request)

    try:
        original_volume = call("GetVolume").audio_volume
        original_mute = call("GetMute").is_mute
        assert call("SetVolume", SetVolume.Request(audio_volume=65)).audio_volume == 65
        assert call("SetVolume", SetVolume.Request(audio_volume=101)).reponse.status.value == 5
        assert call("GetVolume").audio_volume == 65
        assert call("SetMute", SetMute.Request(is_mute=True)).is_mute
        assert call("GetVolume").audio_volume == 65
        assert not call("SetMute", SetMute.Request(is_mute=False)).is_mute
        report["checks"].append("volume/mute coupling and invalid volume rejection")
        wait(lambda: pcm.get_subscription_count() > 0, "PCM subscriber")
        assert focus(package, 2)
        assert not focus(replacement, 1)
        packet = AudioPlayback(pkg_name=package)
        packet.info.channels = 2
        packet.info.sample_rate = 22050
        # Nonzero stereo S16LE exercises actual downmix/resampling. Protocol
        # state alone does not prove that a physical speaker produced sound.
        signal = [int(6000 * math.sin(2 * math.pi * 440 * frame / 22050)) for frame in range(11025)]
        packet.data.data = b"".join(struct.pack("<hh", value, value // 2) for value in signal)
        pcm.publish(packet)
        pcm.publish(AudioPlayback(pkg_name=package))
        wait(lambda: any(item.pkg_name == package and item.state.value == 1 for item in states), "PCM PLAYING")
        wait(lambda: any(item.pkg_name == package and item.state.value == 2 for item in states), "PCM STOPED")
        previous = len(states)
        signal = [int(6000 * math.sin(2 * math.pi * 880 * frame / 22050)) for frame in range(5512)]
        packet.data.data = b"".join(struct.pack("<hh", value, value // 2) for value in signal)
        pcm.publish(packet)
        wait(lambda: any(item.pkg_name == package and item.state.value == 1 for item in states[previous:]),
             "short PCM without end marker PLAYING")
        wait(lambda: any(item.pkg_name == package and item.state.value == 2 for item in states[previous:]),
             "short PCM without end marker STOPED")
        assert focus(replacement, 2)
        wait(lambda: any(item.pkg_name == package and not item.focus_gain for item in notifications),
             "focus preemption")
        abandon(replacement, 1)
        assert not focus(package, 1), "A mismatched lease must not release the owner"
        abandon(replacement, 2)
        assert focus(package, 1)
        abandon(package, 1)
        report["checks"].append("PCM drain, short repeated stream without end marker, focus priority and exact release")
        assert call("PlayAudioFile").reponse.status.value == 5
        invalid_tts = call("PlayTts")
        assert not invalid_tts.tts_resp.is_success and invalid_tts.tts_resp.error_code != 0
        assert call("StopAudioPlay").reponse.status.value == 1
        report["checks"].append("invalid file/TTS rejected and stop service accepted")
        if args.audio_file:
            path = Path(args.audio_file)
            request = PlayAudioFile.Request()
            request.file.pkg_name = package + "_file"
            request.file.file_path = str(path.parent)
            request.file.file_name = path.name
            request.file.priority = 1
            request.file.info.channels = 1
            request.file.info.sample_rate = 16000
            response = call("PlayAudioFile", request)
            assert response.reponse.status.value == 1, response.reponse.message
            wait(lambda: any(item.pkg_name == request.file.pkg_name and item.state.value == 1
                             for item in states), "file PLAYING")
            wait(lambda: any(item.pkg_name == request.file.pkg_name and item.state.value == 2
                             for item in states), "file STOPED")
            report["checks"].append("host PCM file accepted, played and drained")
        if args.tts_text:
            request = PlayTts.Request()
            request.tts_req.text = args.tts_text
            request.tts_req.domain = package
            request.tts_req.trace_id = uuid.uuid4().hex
            request.tts_req.priority_level.value = 6
            response = call("PlayTts", request)
            report["tts"] = {
                "accepted": response.tts_resp.is_success, "error_code": response.tts_resp.error_code,
                "error_message": response.tts_resp.error_message,
            }
            assert response.tts_resp.is_success != args.expect_tts_unavailable, report["tts"]
        microphone = call("GetMicSourceRequest")
        assert microphone.header.status.value in (1, 100)
        selection = call("SetMicSourceRequest", SetMicSourceRequest.Request(mic_source=microphone.mic_source))
        assert selection.header.status.value in (1, 100)
        report["microphone"] = {
            "source": microphone.mic_source, "query_status": microphone.header.status.value,
            "selection_status": selection.header.status.value, "message": selection.header.message,
        }
        begin = len(captures)
        start = time.monotonic()
        spin(4)
        measured = captures[begin:]
        elapsed = time.monotonic() - start
        report["microphone"]["raw_hz"] = len(measured) / elapsed
        report["microphone"]["vad_events"] = [item.audio_vad_state.value for item in vad]
        report["microphone"]["raw_packets"] = len(measured)
        report["microphone"]["max_receive_gap_seconds"] = max(
            (second[0] - first[0] for first, second in zip(measured, measured[1:])), default=0)
        report["microphone"]["vad_packets"] = [
            {"state": item.audio_vad_state.value, "bytes": len(item.audio_data),
             "meas_sec": item.header.meas_stamp.sec, "meas_nanosec": item.header.meas_stamp.nanosec}
            for item in vad]
        assert all(len(item.audio_data) % 2 == 0 for item in vad)
        if selection.header.status.value == 1:
            assert measured, "Recording source accepted without raw audio"
            stamps = []
            for _, message in measured:
                assert message.info.channels == message.mic_channels + message.ref_channels
                assert len(message.data.data) == message.info.size
                assert len(message.data.data) % (message.info.channels * 2) == 0
                frames = len(message.data.data) // (message.info.channels * 2)
                assert abs(frames / message.info.sample_rate - .03) < .001
                stamps.append(message.stamps.sec * 1_000_000_000 + message.stamps.nanosec)
            assert all(second > first for first, second in zip(stamps, stamps[1:]))
            assert 32 <= len(measured) / elapsed <= 35, report["microphone"]
            report["microphone"]["actual_channels"] = measured[-1][1].mic_channels
            report["microphone"]["actual_sample_rate"] = measured[-1][1].info.sample_rate
            report["microphone"]["first_meas_nanoseconds"] = stamps[0]
            report["microphone"]["last_meas_nanoseconds"] = stamps[-1]
            raw_values = [
                value[0] for _, message in measured
                for value in struct.iter_unpack("<h", bytes(message.data.data))]
            report["microphone"]["raw_peak_s16"] = max(map(abs, raw_values), default=0)
        report["dds_publishers"] = {}
        for topic, reliability, durability in (
            ("/aima/hal/audio/focus_response", ReliabilityPolicy.RELIABLE, DurabilityPolicy.TRANSIENT_LOCAL),
            ("/aima/hal/audio/play_state", ReliabilityPolicy.BEST_EFFORT, DurabilityPolicy.TRANSIENT_LOCAL),
            ("/aima/hal/audio/capture", ReliabilityPolicy.RELIABLE, DurabilityPolicy.VOLATILE),
            ("/agent/process_audio_output", ReliabilityPolicy.BEST_EFFORT, DurabilityPolicy.TRANSIENT_LOCAL),
        ):
            wait(lambda: bool(node.get_publishers_info_by_topic(topic)), topic + " discovery")
            publishers = node.get_publishers_info_by_topic(topic)
            assert len(publishers) == 1
            assert publishers[0].qos_profile.reliability == reliability
            assert publishers[0].qos_profile.durability == durability
            report["dds_publishers"][topic] = {
                "reliability": reliability.name, "durability": durability.name}
        observed = [item for item in report["playback_events"] if item["package"] == package]
        # Both repeated streams were explicitly witnessed above; an idle stop
        # or package switch must not emit another STOPED for the drained stream.
        assert [item["state"] for item in observed[:4]] == [1, 2, 1, 2], observed
        assert all(first["state"] != second["state"] for first, second in zip(observed, observed[1:])), observed
        report["passed"] = True
    except Exception as error:
        report["error"] = repr(error)
        raise
    finally:
        try:
            if original_volume is not None and original_mute is not None:
                call("StopAudioPlay")
                abandon(package, 1)
                abandon(package, 2)
                abandon(replacement, 2)
                call("SetVolume", SetVolume.Request(audio_volume=original_volume))
                call("SetMute", SetMute.Request(is_mute=original_mute))
        finally:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            node.destroy_node()
            rclpy.shutdown()
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
