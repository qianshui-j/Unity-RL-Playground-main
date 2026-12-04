"""Switch actual OS capture endpoints without retaining their microphone PCM."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import time

import rclpy
from aimdk_msgs.msg import AudioCapture
from aimdk_msgs.srv import GetMicSourceRequest, SetMicSourceRequest
from fixture_snapshot import FixtureSnapshot


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fixture-directory", type=Path, required=True)
    parser.add_argument("--pulse-tool", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if os.environ.get("ROS_DOMAIN_ID") not in ("193", "194"):
        raise RuntimeError("Use an isolated interface fixture.")
    os.environ["CYCLONEDDS_URI"] = str(
        Path(__file__).resolve().parents[3] / "Assets/StreamingAssets/ZenohBridge/cyclonedds.xml")
    rclpy.init()
    node = rclpy.create_node("aimdk_native_source_switch_probe")
    reader = FixtureSnapshot(args.fixture_directory)
    get = node.create_client(GetMicSourceRequest, "/aimdk_5Fmsgs/srv/GetMicSourceRequest")
    select = node.create_client(SetMicSourceRequest, "/aimdk_5Fmsgs/srv/SetMicSourceRequest")
    request_id = int(time.monotonic() * 1000) % 1_000_000_000
    captures = []
    report = {"passed": False, "physical_external_microphone_verified": False,
              "pcm_retained": False, "selections": []}

    def receive(item):
        captures.append({
            "stamp_ns": item.stamps.sec * 1_000_000_000 + item.stamps.nanosec,
            "sample_rate": item.info.sample_rate, "channels": item.info.channels,
            "mic_channels": item.mic_channels, "reference_channels": item.ref_channels,
            "bytes": len(item.data.data)})

    node.create_subscription(AudioCapture, "/aima/hal/audio/capture", receive, 128)

    def wait(predicate, label, seconds=20):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.01)
            if predicate():
                return
        raise TimeoutError(label)

    def call(client, request):
        wait(client.service_is_ready, "MIC service discovery")
        future = client.call_async(request)
        wait(future.done, "MIC service response")
        return future.result()

    def fixture(operation, **values):
        nonlocal request_id
        request_id += 1
        path = args.fixture_directory / "command.pending"
        path.write_text(json.dumps(dict(request_id=request_id, operation=operation, **values)))
        os.replace(path, args.fixture_directory / "command.json")
        wait(lambda: reader.matches(lambda value: value["completed_request"] == request_id),
             "source fixture " + operation)
        assert reader.read()["accepted"]

    try:
        wait(lambda: reader.matches(lambda value: value["recording"]), "real native input")
        devices = reader.read()["devices"]
        assert "Monitor of RDP Sink" in devices and "RDP Source" in devices, devices
        fixture("names", built_in="Monitor of RDP Sink", external="RDP Source")
        for source, expected_name in ((0, "RDPSink.monitor"), (1, "RDPSource"), (0, "RDPSink.monitor")):
            previous_stamp = captures[-1]["stamp_ns"] if captures else 0
            response = call(select, SetMicSourceRequest.Request(mic_source=source))
            assert response.header.status.value == 1, response.header.message
            query = call(get, GetMicSourceRequest.Request())
            assert query.header.status.value == 1 and query.mic_source == source
            wait(lambda: reader.matches(lambda value: value["recording"] and value["captured_frames"] >= 480)
                 and captures and captures[-1]["stamp_ns"] > previous_stamp, "fresh selected source data")
            graph = json.loads(subprocess.run(
                [str(args.pulse_tool)], check=True, capture_output=True, text=True).stdout)
            source_ids = {item["index"] for item in graph["sources"] if item["name"] == expected_name}
            assert len(graph["capture_streams"]) == 1
            assert graph["capture_streams"][0]["source_index"] in source_ids, graph
            report["selections"].append({
                "logical_source": source, "actual_os_endpoint": expected_name,
                "fixture": reader.read(), "raw_metadata": captures[-1], "pulse_graph": graph})
        report["passed"] = True
    except Exception as error:
        report["error"] = repr(error)
        raise
    finally:
        try:
            fixture("restore")
        except Exception as cleanup_error:
            report["cleanup_error"] = repr(cleanup_error)
        report["last_fixture"] = reader.read()
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
