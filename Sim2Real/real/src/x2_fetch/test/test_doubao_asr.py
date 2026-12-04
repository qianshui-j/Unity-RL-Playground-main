import io
import json
import struct
import wave

import pytest

from x2_fetch.doubao_asr import DoubaoTranscriber, parse_transcript, pcm_wav


def test_pcm_wrapped_as_16khz_mono_wav():
    pcm = b"\x01\x00" * 160
    with wave.open(io.BytesIO(pcm_wav(pcm))) as wav:
        assert (wav.getnchannels(), wav.getsampwidth(), wav.getframerate()) == (1, 2, 16000)
        assert wav.readframes(160) == pcm


@pytest.mark.parametrize("pcm", [b"", b"x", b"00" * 320001])
def test_invalid_pcm_not_sent(pcm):
    with pytest.raises(ValueError):
        pcm_wav(pcm)


def test_transcript_keeps_negation_and_never_interprets_command():
    assert parse_transcript('{"text":"不要去厨房拿水"}') == "不要去厨房拿水"
    assert parse_transcript('```json\n{"text":"厨房"}\n```') == "厨房"
    for response in ('好的，我去厨房', '{"text":true}', '[]', None):
        with pytest.raises((ValueError, TypeError)):
            parse_transcript(response)


def transcriber(tmp_path, monkeypatch):
    monkeypatch.delenv("ARK_API_KEY", raising=False)
    keyfile = tmp_path / "secret.json"
    keyfile.write_text('{"api_key":"test-secret-never-log"}')
    config = tmp_path / "grasp.yaml"
    config.write_text(json.dumps({"x2_grounding": {"ros__parameters": {
        "api_key_file": str(keyfile), "base_url": "https://ark.cn-beijing.volces.com/api/v3"}}}))
    return DoubaoTranscriber(config)


def test_silence_skips_cloud_and_secrets_redacted_on_error(tmp_path, monkeypatch):
    t = transcriber(tmp_path, monkeypatch)
    def fail(**kwargs):
        raise RuntimeError("credential test-secret-never-log rejected")
    monkeypatch.setattr(type(t.client), "create_chat_completion", lambda self, **kwargs: fail(**kwargs))
    assert t.transcribe(b"\0\0" * 16000) == ""
    with pytest.raises(RuntimeError, match="<redacted>") as error:
        t.transcribe(struct.pack("<h", 1000) * 16000)
    assert "test-secret-never-log" not in str(error.value)


def test_payload_uses_audio_model_and_actual_audio_only(tmp_path, monkeypatch):
    t = transcriber(tmp_path, monkeypatch)
    def completion(self, *, model, messages):
        assert model == "doubao-seed-2-1-lite-260915"
        content = messages[0]["content"]
        assert content[0]["input_audio"]["format"] == "wav"
        assert "厨房" not in content[1]["text"]
        return {"choices": [{"message": {"content": '{"text":"去厨房拿水"}'}}]}
    monkeypatch.setattr(type(t.client), "create_chat_completion", completion)
    assert t.transcribe(struct.pack("<h", 1000) * 16000) == "去厨房拿水"
