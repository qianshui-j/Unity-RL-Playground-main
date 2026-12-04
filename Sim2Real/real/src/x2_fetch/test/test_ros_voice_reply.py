"""Standalone ASR -> real ROS TTS stub -> mute/resume, no motion interfaces."""
import os
import sys
import threading
import time
from types import SimpleNamespace
import pytest
rclpy = pytest.importorskip('rclpy')
pytestmark = pytest.mark.skipif(
    os.environ.get('ROS_DOMAIN_ID') != '187' or os.environ.get('ROS_LOCALHOST_ONLY') != '1',
    reason='ROS integration requires isolated localhost domain 187')


def wait(predicate, timeout=6):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return
        time.sleep(0.02)
    raise AssertionError('reply test timed out')


@pytest.mark.parametrize('success', [True, False])
def test_asr_reply_and_echo_gate_without_map(monkeypatch, success):
    from rclpy.node import Node
    from rclpy.executors import MultiThreadedExecutor
    from aimdk_msgs.msg import ProcessedAudioOutput
    from aimdk_msgs.srv import PlayTts
    from x2_fetch import doubao_asr
    from x2_fetch.audio_asr import AudioASR
    from x2_fetch.raw_wake import RawWake
    from x2_fetch.voice_reply import VoiceReply
    monkeypatch.setattr(doubao_asr, 'DoubaoTranscriber', lambda *args: SimpleNamespace(
        transcribe=lambda pcm: '去 客厅 给我拿一瓶水'))
    monkeypatch.setattr(VoiceReply, 'playback_guard', lambda *args: 0.1)
    monkeypatch.setitem(sys.modules, 'webrtcvad', SimpleNamespace(Vad=lambda mode: object()))
    rclpy.init(args=['--ros-args', '-p', 'backend:=doubao', '-p', 'require_task_idle:=true',
                     '-p', 'status_topic:=/x2_asr_test/status', '-p', 'text_topic:=/x2_asr_test/text'])
    asr, raw, reply = AudioASR(), RawWake(), VoiceReply()
    fake = Node('reply_tts_stub')
    calls = []
    def utterance():
        for state in (1, 2, 3):
            msg = ProcessedAudioOutput(audio_data=[0, 0] * 100)
            msg.audio_vad_state.value = state
            asr.audio(msg)
    def speak(request, response):
        assert not asr.listening and not raw.listening
        before = asr.utterances
        utterance()  # Microphone echo during TTS must not be sent for recognition.
        assert asr.utterances == before
        calls.append(request.tts_req.text)
        response.header.header.code = 0
        response.tts_resp.is_success = success
        response.tts_resp.error_message = '' if success else 'test TTS failure'
        return response
    service = fake.create_service(PlayTts, '/aimdk_5Fmsgs/srv/PlayTts', speak)
    executor = MultiThreadedExecutor(num_threads=6)
    for node in (asr, raw, reply, fake):
        executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        wait(lambda: asr.listening and raw.listening)
        for expected in (1, 2):
            utterance()
            wait(lambda: len(calls) == expected)
            wait(lambda: reply.phase == 'idle' and asr.listening and raw.listening)
        assert calls == ['好嘞，我这就去客厅帮你拿'] * 2
        assert asr.utterances == 2
        if not success:
            assert '播报失败' in reply.error
    finally:
        reply.close()
        asr.stopping.set()
        asr.worker.join(timeout=2)
        executor.shutdown(timeout_sec=3)
        thread.join(timeout=3)
        for node in (asr, raw, reply, fake):
            node.destroy_node()
        rclpy.shutdown()
