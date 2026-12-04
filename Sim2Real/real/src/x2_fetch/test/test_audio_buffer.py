import pytest
from x2_fetch.audio_buffer import UtteranceBuffer


def test_complete_utterance_includes_begin_and_end_frames():
    b = UtteranceBuffer(0)
    assert b.push(0, 1, b"ab", 0) is None
    assert b.push(0, 2, b"cd", 1) is None
    assert b.push(0, 3, b"ef", 2) == b"abcdef"
    assert b.push(0, 3, b"gh", 3) is None


def test_auto_locks_one_microphone_until_end():
    b = UtteranceBuffer(-1)
    b.push(1, 1, b"ab", 0)
    assert b.push(0, 1, b"xx", 1) is None
    assert b.push(0, 3, b"xx", 2) is None
    assert b.push(1, 3, b"cd", 3) == b"abcd"
    b.push(0, 1, b"ef", 4)
    assert b.push(0, 3, b"gh", 5) == b"efgh"


def test_wrong_stream_or_missing_begin_never_produces_text():
    b = UtteranceBuffer(0)
    assert b.push(1, 1, b"ab", 0) is None
    assert b.push(1, 3, b"ab", 1) is None
    assert b.push(0, 3, b"ab", 2) is None


@pytest.mark.parametrize("data, end_time", [(b"ab", 26), (b"x" * 640002, 1), (b"x", 1)])
def test_stale_oversized_or_partial_pcm_is_discarded(data, end_time):
    b = UtteranceBuffer(0)
    b.push(0, 1, b"", 0)
    assert b.push(0, 3, data, end_time) is None


def test_clear_discards_inflight_task_audio():
    b = UtteranceBuffer(0)
    b.push(0, 1, b"ab", 0)
    b.clear()
    assert b.push(0, 3, b"cd", 1) is None
