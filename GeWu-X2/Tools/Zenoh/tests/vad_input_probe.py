"""Validate VAD against a controlled signal captured from a real OS loopback endpoint."""
import argparse
import gzip
import json
import math
import os
from pathlib import Path
import time
import uuid

import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from aimdk_msgs.msg import AudioCapture, AudioPlayback, ProcessedAudioOutput
from aimdk_msgs.srv import (
    AbandonAudioFocus, GetMicSourceRequest, GetMute, GetVolume, RequestAudioFocus,
    SetMicSourceRequest, SetMute, SetVolume, StopAudioPlay,
)
from fixture_snapshot import FixtureSnapshot


def nanoseconds(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--fixture-directory", type=Path, required=True)
    parser.add_argument("--pulse-graph", type=Path, required=True)
    parser.add_argument("--source-name", default="RDPSink.monitor")
    args = parser.parse_args()
    if os.environ.get("ROS_DOMAIN_ID") not in ("193", "194"):
        raise RuntimeError("Use an isolated interface fixture in domain 193 or 194.")
    graph = json.loads(args.pulse_graph.read_text())
    source_ids = {item["index"] for item in graph["sources"] if item["name"] == args.source_name}
    assert source_ids and len(graph["capture_streams"]) == 1, graph
    assert graph["capture_streams"][0]["source_index"] in source_ids, graph
    args.output.parent.mkdir(parents=True, exist_ok=True)
    report = {"passed": False, "input_kind": "real_system_loopback",
              "physical_microphone_or_hotplug_verified": False, "input_graph": graph, "checks": []}
    os.environ["CYCLONEDDS_URI"] = str(
        Path(__file__).resolve().parents[3] / "Assets/StreamingAssets/ZenohBridge/cyclonedds.xml")
    rclpy.init()
    node = rclpy.create_node("aimdk_controlled_vad_probe")
    raw, vad, clients = [], [], {}
    package = "controlled_vad_" + uuid.uuid4().hex
    qos = QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
    node.create_subscription(AudioCapture, "/aima/hal/audio/capture",
                             lambda item: raw.append((time.monotonic(), item)), 256)
    node.create_subscription(ProcessedAudioOutput, "/agent/process_audio_output",
                             lambda item: vad.append((time.monotonic(), item)), qos)
    publisher = node.create_publisher(AudioPlayback, "/aima/hal/audio/playback", 16)
    types = {kind.__name__: kind for kind in (
        AbandonAudioFocus, GetMicSourceRequest, GetMute, GetVolume, RequestAudioFocus,
        SetMicSourceRequest, SetMute, SetVolume, StopAudioPlay)}
    original_volume = original_mute = None
    request_id = int(time.monotonic() * 1000) % 1_000_000_000
    snapshots = FixtureSnapshot(args.fixture_directory)

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.01)

    def wait(predicate, label, seconds=15):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.01)
            if predicate():
                return
        raise TimeoutError(label)

    def call(name, request=None):
        kind = types[name]
        if name not in clients:
            clients[name] = node.create_client(kind, "/aimdk_5Fmsgs/srv/" + name)
        client = clients[name]
        wait(client.service_is_ready, name + " discovery")
        future = client.call_async(request if request is not None else kind.Request())
        wait(future.done, name + " response")
        return future.result()

    def state():
        return snapshots.read()

    def fixture(operation, **values):
        nonlocal request_id
        request_id += 1
        path = args.fixture_directory / "command.pending"
        path.write_text(json.dumps(dict(request_id=request_id, operation=operation, **values)))
        os.replace(path, args.fixture_directory / "command.json")
        wait(lambda: snapshots.matches(lambda value: value["completed_request"] == request_id),
             "fixture " + operation)
        result = state()
        assert result["accepted"], result
        return result

    def play(signal):
        request = RequestAudioFocus.Request()
        request.focus_requester.pkg_name = package
        request.focus_requester.priority = 1
        assert call("RequestAudioFocus", request).focus_response.focus_gain
        packet = AudioPlayback(pkg_name=package)
        packet.info.channels = 1
        packet.info.sample_rate = 16000
        packet.data.data = np.rint(np.clip(signal, -1, 1) * 32767).astype("<i2").tobytes()
        publisher.publish(packet)
        publisher.publish(AudioPlayback(pkg_name=package))

    def mono(message):
        channels, rate = message.info.channels, message.info.sample_rate
        data = np.frombuffer(bytes(message.data.data), dtype="<i2").reshape(-1, channels)
        samples = data.astype(np.float64).mean(axis=1)
        if rate == 16000:
            return samples
        count = round(len(samples) * 16000 / rate)
        return np.interp(np.arange(count) * rate / 16000, np.arange(len(samples)), samples)

    try:
        wait(lambda: snapshots.matches(lambda value: value["recording"]) and raw
             and publisher.get_subscription_count() > 0, "native loopback capture ready", 60)
        original_volume = call("GetVolume").audio_volume
        original_mute = call("GetMute").is_mute
        call("SetVolume", SetVolume.Request(audio_volume=100))
        call("SetMute", SetMute.Request(is_mute=False))
        call("StopAudioPlay")
        spin(1)
        wait(lambda: not state()["voice_active"], "quiet loopback baseline")
        raw_start, vad_start = len(raw), len(vad)
        low = .005 * np.sin(2 * np.pi * 220 * np.arange(6400) / 16000)
        voice = .25 * np.sin(2 * np.pi * 440 * np.arange(19200) / 16000)
        signal = np.concatenate((low, voice, np.zeros(14400)))
        play(signal)
        wait(lambda: any(item.audio_vad_state.value == 3 for _, item in vad[vad_start:]),
             "controlled VAD end", 15)
        spin(.2)
        events = [item for _, item in vad[vad_start:]]
        states = [item.audio_vad_state.value for item in events]
        assert states[0] == 1 and states[-1] == 3 and states.count(1) == states.count(3) == 1, states
        assert all(value == 2 for value in states[1:-1])
        assert all(second.header.sequence == first.header.sequence + 1
                   for first, second in zip(events, events[1:])), "VAD sequence gap"
        assert len(events[0].audio_data) == 6400, "BEGIN must carry the configured 200ms total window"
        assert all(len(item.audio_data) == 1280 for item in events[1:])
        first_after_begin = nanoseconds(events[1].header.meas_stamp) - nanoseconds(events[0].header.meas_stamp)
        assert abs(first_after_begin / 1e9 - .2) < .002
        intervals = [
            (nanoseconds(second.header.meas_stamp) - nanoseconds(first.header.meas_stamp)) / 1e9
            for first, second in zip(events[1:], events[2:])]
        assert all(abs(value - .04) < .002 for value in intervals), intervals
        samples = [(nanoseconds(item.stamps), mono(item)) for _, item in raw[raw_start:]]
        assert all(second[0] > first[0] for first, second in zip(samples, samples[1:]))
        origin = samples[0][0]
        reference = np.concatenate([item for _, item in samples])
        matches = []
        for event in events:
            offset = round((nanoseconds(event.header.meas_stamp) - origin) * 16000 / 1e9)
            actual = np.frombuffer(bytes(event.audio_data), dtype="<i2").astype(np.float64)
            expected = reference[offset:offset + len(actual)]
            assert offset >= 0 and len(expected) == len(actual), (offset, len(actual), len(reference))
            maximum_error = float(np.max(np.abs(expected - actual)))
            assert maximum_error <= 2, maximum_error
            matches.append(maximum_error)
        report["controlled_signal"] = {
            "states": states, "begin_samples": len(events[0].audio_data) // 2,
            "processing_samples": 640, "processing_intervals": intervals,
            "raw_packets": len(samples), "raw_to_vad_maximum_s16_error": max(matches),
            "begin_window_includes_trigger_frame": True,
        }
        report["checks"].append("controlled BEGIN/PROCESSING/END and payload match real raw capture")
        before = len(vad)
        play(np.concatenate((.25 * np.sin(2 * np.pi * 440 * np.arange(32000) / 16000), np.zeros(16000))))
        wait(lambda: any(item.audio_vad_state.value == 1 for _, item in vad[before:]), "second BEGIN")
        fixture("disable")
        wait(lambda: any(item.audio_vad_state.value == 3 and not item.audio_data
                         for _, item in vad[before:]), "disabled source emits empty END")
        assert call("GetMicSourceRequest").header.status.value == 100
        call("StopAudioPlay")
        previous_raw_stamp = nanoseconds(raw[-1][1].stamps)
        fixture("enable")
        wait(lambda: snapshots.matches(lambda value: value["recording"] and value["captured_frames"] >= 480)
             and nanoseconds(raw[-1][1].stamps) > previous_raw_stamp, "fresh native recording restored")
        assert call("GetMicSourceRequest").header.status.value == 1
        report["checks"].append("disable ends active stream and re-enable opens native source")
        fixture("names", external="AIMDK deliberately absent external device")
        response = call("SetMicSourceRequest", SetMicSourceRequest.Request(mic_source=7))
        assert response.header.status.value == 100
        assert call("GetMicSourceRequest").header.status.value == 1 and state()["recording"]
        report["checks"].append("unavailable external selection preserves existing real recording")
        fixture("names", built_in="AIMDK deliberately absent built-in device",
                external="AIMDK deliberately absent external device")
        fixture("disable")
        fixture("enable")
        assert call("GetMicSourceRequest").header.status.value == 100
        spin(.2)
        baseline = len(raw)
        spin(.3)
        assert len(raw) == baseline, "No fabricated raw stream when source is unavailable"
        previous_raw_stamp = nanoseconds(raw[-1][1].stamps)
        fixture("restore")
        wait(lambda: snapshots.matches(lambda value: value["recording"] and value["captured_frames"] >= 480)
             and len(raw) > baseline and nanoseconds(raw[-1][1].stamps) > previous_raw_stamp,
             "fresh native source restored after failure")
        report["checks"].append("controlled unavailable configuration stops data and recovers")
        report["passed"] = True
    except Exception as error:
        report["error"] = repr(error)
        raise
    finally:
        report["last_fixture"] = state()
        with gzip.open(args.output.with_suffix(".capture.jsonl.gz"), "wt", encoding="utf-8", compresslevel=1) as trace:
            for received, item in raw:
                trace.write(json.dumps({
                    "kind": "raw", "received": received, "measured_ns": nanoseconds(item.stamps),
                    "sample_rate": item.info.sample_rate, "channels": item.info.channels,
                    "pcm_s16le_hex": bytes(item.data.data).hex()}) + "\n")
            for received, item in vad:
                trace.write(json.dumps({
                    "kind": "vad", "received": received, "measured_ns": nanoseconds(item.header.meas_stamp),
                    "sequence": item.header.sequence, "state": item.audio_vad_state.value,
                    "stream_id": item.stream_id, "pcm_s16le_hex": bytes(item.audio_data).hex()}) + "\n")
        if original_volume is not None and original_mute is not None:
            call("StopAudioPlay")
            call("SetVolume", SetVolume.Request(audio_volume=original_volume))
            call("SetMute", SetMute.Request(is_mute=original_mute))
        args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
