"""Actual ROS subscriptions and status, fake PCM only; no robot calls."""
import json
import os
import sys
import time
from types import SimpleNamespace

import pytest

rclpy = pytest.importorskip("rclpy")
pytestmark = pytest.mark.skipif(
    os.environ.get("ROS_DOMAIN_ID") != "187" or os.environ.get("ROS_LOCALHOST_ONLY") != "1",
    reason="ROS integration requires isolated localhost domain 187")


def test_raw_subscription_waits_for_localization_and_resets_partial_speech(monkeypatch):
    from std_msgs.msg import String
    from x2_fetch.raw_wake import RawWake
    monkeypatch.setitem(sys.modules, "webrtcvad", SimpleNamespace(
        Vad=lambda mode: SimpleNamespace(is_speech=lambda frame, rate: any(frame))))
    rclpy.init(args=["--ros-args", "-p", "require_localization:=true"])
    node = RawWake()
    ready = String(data='{"stage":"idle","audio_enabled":true}')
    def frame(voiced):
        node.audio(SimpleNamespace(mic_channels=1, ref_channels=0,
            info=SimpleNamespace(sample_rate=16000, sample_format="S16LE", coding_format="pcm"),
            data=SimpleNamespace(data=(b"\x01\x00" if voiced else b"\x00\x00") * 480)))
    try:
        assert node.audio_subscription is None
        frame(True)
        assert node.count == 0
        node.status(String(data='{"stage":"idle"}'))
        assert node.audio_subscription is None
        node.status(ready)
        assert node.audio_subscription is not None
        for _ in range(5): frame(True)
        assert node.recorder.frames
        node.status(String(data='{"stage":"idle","audio_enabled":false}'))
        assert node.audio_subscription is None and not node.recorder.frames
        node.status(ready)
        for _ in range(27): frame(False)
        assert node.utterances == 0
        for _ in range(5): frame(True)
        for _ in range(27): frame(False)
        assert node.utterances == 1
        node.status(String(data='{"stage":"accepting","audio_enabled":false}'))
        assert node.audio_subscription is None
        node.status(ready)
        node.last_status = time.monotonic() - 4
        node.check_status()
        assert node.audio_subscription is None and not node.listening
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize("navigation_required", [False, True])
def test_task_status_enables_audio_only_after_correct_readiness(tmp_path, monkeypatch, navigation_required):
    from std_msgs.msg import Bool
    from x2_fetch.node import FetchNode
    points = tmp_path / "points.yaml"
    points.write_text("frame_id: map\nwaypoints: []\nroute: []\n")
    rclpy.init(args=["--ros-args", "-p", f"points_file:={points}",
                     "-p", f"require_navigation_ready:={str(navigation_required).lower()}"])
    node = FetchNode()
    statuses = []
    monkeypatch.setattr(node.status_pub, "publish", lambda msg: statuses.append(json.loads(msg.data)))
    def enabled():
        node.publish_status()
        return statuses[-1]["audio_enabled"]
    try:
        assert not enabled()
        if navigation_required:
            node.on_localized(Bool(data=True))
            assert not enabled()  # Localization alone is insufficient before Nav2 is ready.
            node.on_ready(Bool(data=True))
        else:
            node.on_ready(Bool(data=True))
            assert not enabled()  # Preview must use the actual localization lock.
            node.on_localized(Bool(data=True))
        assert enabled()
        node.stage("outbound")
        assert not enabled()
        node.stage("completed")
        assert enabled()
        (node.on_ready if navigation_required else node.on_localized)(Bool(data=False))
        assert not enabled()
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize("tts_success", [True, False])
def test_greeting_precedes_listening_without_localization(tmp_path, monkeypatch, tts_success):
    import threading
    from aimdk_msgs.srv import PlayTts
    from std_msgs.msg import String
    from x2_fetch.node import FetchNode
    points = tmp_path / "points.yaml"
    points.write_text("frame_id: map\nwaypoints: []\nroute: []\n")
    rclpy.init(args=["--ros-args", "-p", f"points_file:={points}",
                     "-p", "startup_greeting:=true", "-p", "listen_requires_localization:=false"])
    node = FetchNode()
    node.greeting_timer.cancel()
    statuses, spoken = [], []
    entered, finish = threading.Event(), threading.Event()
    monkeypatch.setattr(node.status_pub, "publish", lambda msg: statuses.append(json.loads(msg.data)))
    def call(client, request):
        spoken.append(request.tts_req.text)
        entered.set()
        assert finish.wait(3)
        response = PlayTts.Response()
        response.tts_resp.is_success = tts_success
        response.tts_resp.error_message = "" if tts_success else "fake failure"
        return response
    monkeypatch.setattr(node, "call", call)
    worker = threading.Thread(target=node.greet)
    try:
        node.publish_status()
        assert not statuses[-1]["audio_enabled"]
        worker.start()
        assert entered.wait(2)
        assert spoken == ["你好，有什么需要帮忙的吗？"]
        assert not node.cfg["execute"]  # Greeting still speaks in motion preview.
        assert node.phase == "greeting" and not node.localized
        node.on_text(String(data="去厨房帮我拿水"))
        assert node.phase == "greeting"
        finish.set()
        worker.join(.1)
        assert worker.is_alive()  # TTS acknowledgement is not playback completion.
        worker.join(8)
        assert not worker.is_alive()
        assert statuses[-1]["audio_enabled"] and not node.ready and not node.localized
        node.stage("accepting")
        assert not statuses[-1]["audio_enabled"]
        node.stage("completed")
        assert statuses[-1]["audio_enabled"]
    finally:
        finish.set()
        node.stop.set()
        worker.join(3)
        node.close(); node.destroy_node(); rclpy.shutdown()


@pytest.mark.parametrize("execute", [False, True])
def test_nav2_greeting_waits_for_readiness_and_audio_frontends(tmp_path, monkeypatch, execute):
    import threading
    from aimdk_msgs.srv import PlayTts
    from std_msgs.msg import Bool, String
    from x2_fetch.node import FetchNode

    points = tmp_path / "points.yaml"
    points.write_text("frame_id: map\nwaypoints: []\nroute: []\n")
    rclpy.init(args=["--ros-args", "-p", f"points_file:={points}",
        "-p", f"execute:={str(execute).lower()}",
        "-p", f"require_navigation_ready:={str(execute).lower()}",
        "-p", "startup_greeting:=true", "-p", "greeting_requires_localization:=true",
        "-p", "greeting_wait_for_asr:=true", "-p", "greeting_raw_topic:=/x2_fetch/raw_vad"])
    node = FetchNode()
    node.greeting_timer.cancel()
    publishers, statuses, spoken = {}, [], []
    entered, finish = threading.Event(), threading.Event()
    monkeypatch.setattr(node, "count_publishers", lambda topic: publishers.get(topic, 0))
    monkeypatch.setattr(node.status_pub, "publish", lambda msg: statuses.append(json.loads(msg.data)))
    def call(client, request):
        spoken.append(request.tts_req.text)
        entered.set()
        assert finish.wait(3)
        response = PlayTts.Response()
        response.tts_resp.is_success = True
        return response
    monkeypatch.setattr(node, "call", call)
    try:
        publishers.update({"/x2_fetch/asr_text": 1, "/x2_fetch/raw_vad": 1})
        node.on_ready(Bool(data=True))
        node.start_greeting()
        assert node.worker is None  # Nav2 ready alone cannot replace localization.
        node.on_ready(Bool(data=False))
        node.on_localized(Bool(data=True))
        if execute:
            node.start_greeting()
            assert node.worker is None  # Execution also waits for Nav2 readiness.
            node.on_ready(Bool(data=True))
        publishers.clear()
        node.start_greeting()
        assert node.worker is None
        publishers["/x2_fetch/asr_text"] = 1
        node.start_greeting()
        assert node.worker is None  # Raw audio frontend must be initialized too.
        publishers["/x2_fetch/raw_vad"] = 1
        node.start_greeting()
        assert entered.wait(2)
        assert spoken == ["你好，有什么需要帮忙的吗？"]
        node.publish_status()
        assert not statuses[-1]["audio_enabled"]
        node.on_text(String(data="去桌子拿水"))
        assert node.phase == "greeting"
        finish.set()
        node.worker.join(.1)
        assert node.worker.is_alive()  # Wait for playback after TTS acknowledgement.
        node.worker.join(8)
        assert not node.worker.is_alive()
        assert node.phase == "idle" and statuses[-1]["audio_enabled"]
        node.on_ready(Bool(data=False))
        node.on_localized(Bool(data=False))
        assert not statuses[-1]["audio_enabled"]
    finally:
        finish.set()
        node.close(); node.destroy_node(); rclpy.shutdown()


def test_early_command_waits_for_navigation_before_task(tmp_path, monkeypatch):
    import threading
    import x2_fetch.node as module
    points = tmp_path / "points.yaml"
    points.write_text("frame_id: map\nwaypoints: []\nroute: []\n")
    rclpy.init(args=["--ros-args", "-p", f"points_file:={points}", "-p", "execute:=true",
                     "-p", "bridge_required:=false", "-p", "listen_requires_localization:=false"])
    node = module.FetchNode()
    events = []
    monkeypatch.setattr(node, "say", lambda *a, **k: events.append("reply"))
    monkeypatch.setattr(module, "run_task", lambda *a: events.append("task"))
    worker = threading.Thread(target=node.run, args=(None,))
    try:
        worker.start()
        deadline=time.monotonic()+2
        while node.phase != "waiting_for_navigation" and time.monotonic()<deadline:
            time.sleep(.01)
        assert node.phase == "waiting_for_navigation" and events == []
        node.ready=True
        worker.join(2)
        assert events == ["reply", "task"]
    finally:
        node.stop.set(); worker.join(2)
        node.close(); node.destroy_node(); rclpy.shutdown()
