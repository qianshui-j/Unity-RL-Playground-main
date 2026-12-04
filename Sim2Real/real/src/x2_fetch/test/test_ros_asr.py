"""ROS wiring test with deterministic recognizer, never uses real microphone."""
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


@pytest.mark.parametrize("gated", [False, True])
@pytest.mark.parametrize("backend", ["vosk", "doubao"])
@pytest.mark.parametrize("localized", [False, True])
def test_standalone_text_keywords_and_task_gate(tmp_path, monkeypatch, gated, backend, localized):
    from aimdk_msgs.msg import ProcessedAudioOutput
    from std_msgs.msg import String
    from x2_fetch.audio_asr import AudioASR
    class Recognizer:
        def __init__(self, *args): pass
        def AcceptWaveform(self, data): return False
        def FinalResult(self): return '{"text":"去 厨房 拿 水"}'
    monkeypatch.setitem(sys.modules, "vosk", SimpleNamespace(Model=lambda path: object(),
                                                            KaldiRecognizer=Recognizer))
    if backend == "doubao":
        from x2_fetch import doubao_asr
        monkeypatch.setattr(doubao_asr, "DoubaoTranscriber", lambda *args: SimpleNamespace(
            transcribe=lambda pcm: "去 厨房 拿 水"))
    (tmp_path / "am").mkdir()
    (tmp_path / "am/final.mdl").touch()
    rclpy.init(args=["--ros-args", "-p", f"model_path:={tmp_path}",
                     "-p", f"backend:={backend}",
                     "-p", f"require_localization:={str(localized).lower()}",
                     "-p", f"require_task_idle:={str(gated).lower()}", "-p", "stream_id:=-1",
                     "-p", "text_topic:=/x2_asr_test/text", "-p", "keyword_topic:=/x2_asr_test/keywords"])
    node = AudioASR()
    texts, keywords = [], []
    node.create_subscription(String, "/x2_asr_test/text", lambda m: texts.append(m.data), 10)
    node.create_subscription(String, "/x2_asr_test/keywords", lambda m: keywords.append(json.loads(m.data)), 10)
    def utterance():
        for state in (1, 2, 3):
            frame = ProcessedAudioOutput(stream_id=1, audio_data=[0, 0] * 100)
            frame.audio_vad_state.value = state
            node.audio(frame)
    try:
        if gated or localized:
            assert node.audio_subscription is None
            utterance()
            assert node.utterances == 0
            node.status(String(data='{"stage":"idle"}'))
            if localized:
                assert node.audio_subscription is None
                utterance()
                assert node.utterances == 0
                node.status(String(data='{"stage":"idle","audio_enabled":true}'))
        assert node.audio_subscription is not None
        utterance()
        deadline = time.monotonic() + 5
        while not (texts and keywords) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert texts == ["去厨房拿水"]
        assert keywords[0]["matched_keywords"] == ["厨房", "水"]
        if gated or localized:
            node.status(String(data='{"stage":"outbound"}'))
            assert node.audio_subscription is None
            utterance()
            assert node.utterances == 1
    finally:
        node.stopping.set()
        node.worker.join(timeout=2)
        node.destroy_node()
        rclpy.shutdown()


def test_localization_loss_discards_inflight_and_partial_audio(monkeypatch):
    import threading
    from aimdk_msgs.msg import ProcessedAudioOutput
    from std_msgs.msg import String
    from x2_fetch import doubao_asr
    from x2_fetch.audio_asr import AudioASR
    started, release, finished = threading.Event(), threading.Event(), threading.Event()
    calls = []
    def transcribe(pcm):
        calls.append(pcm)
        if len(calls) == 1:
            started.set()
            assert release.wait(4.0)
            finished.set()
            return "过期指令"
        return "新的指令"
    monkeypatch.setattr(doubao_asr, "DoubaoTranscriber", lambda *args: SimpleNamespace(transcribe=transcribe))
    rclpy.init(args=["--ros-args", "-p", "backend:=doubao", "-p", "require_localization:=true"])
    node = AudioASR()
    texts = []
    node.create_subscription(String, "/x2_fetch/asr_text", lambda m: texts.append(m.data), 10)
    ready = String(data='{"stage":"idle","audio_enabled":true}')
    lost = String(data='{"stage":"idle","audio_enabled":false}')
    def frame(state):
        msg = ProcessedAudioOutput(stream_id=0, audio_data=[0, 0] * 100)
        msg.audio_vad_state.value = state
        node.audio(msg)
    def spin_until(predicate):
        deadline = time.monotonic() + 4
        while not predicate() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
        assert predicate()
    try:
        node.status(ready)
        frame(1)
        frame(3)
        assert started.wait(2.0)
        frame(1)
        frame(3)  # Queue another utterance while the first is in flight.
        frame(1)  # Also leave an incomplete recording.
        assert not node.queue.empty() and node.buffer.data is not None
        node.status(lost)
        assert node.audio_subscription is None
        assert node.queue.empty() and node.buffer.data is None
        node.status(ready)
        frame(3)  # A tail from before loss cannot complete an old recording.
        release.set()
        assert finished.wait(2.0)
        frame(1)
        frame(3)
        spin_until(lambda: texts)
        assert texts == ["新的指令"]
        assert len(calls) == 2
        node.last_status = time.monotonic() - 4.0
        node.check_status()
        assert not node.listening and node.audio_subscription is None
    finally:
        release.set()
        node.stopping.set()
        node.worker.join(timeout=2)
        node.destroy_node()
        rclpy.shutdown()
