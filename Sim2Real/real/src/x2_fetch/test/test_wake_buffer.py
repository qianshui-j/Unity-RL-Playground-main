import struct
import pytest
from x2_fetch.wake_buffer import CommandRecorder, extract_microphone

FRAME = b'\x01\x00' * 480


def test_microphone_excludes_reference_channels():
    data = struct.pack('<12h', 1, 2, 3, 4, 1000, 2000, 5, 6, 7, 8, 3000, 4000)
    assert extract_microphone(data, 4, 2, 0) == struct.pack('<2h', 1, 5)
    assert extract_microphone(data, 4, 2, 3) == struct.pack('<2h', 4, 8)
    with pytest.raises(ValueError):
        extract_microphone(data, 4, 2, 4)
    with pytest.raises(ValueError):
        extract_microphone(data[:-1], 4, 2, 0)


def test_continuous_speech_preserves_start_and_rearms():
    recorder = CommandRecorder()
    for _ in range(2):
        for _ in range(20):
            assert recorder.push(FRAME, False) is None
        for _ in range(5):
            assert recorder.push(FRAME, True) is None
        for _ in range(26):
            assert recorder.push(FRAME, False) is None
        # 9 pre-roll + 5 speech + 27 silence frames, including first speech frame.
        assert recorder.push(FRAME, False) == FRAME * 41


def test_silence_and_short_noise_discarded():
    recorder = CommandRecorder()
    for _ in range(1000):
        assert recorder.push(FRAME, False) is None
    recorder.push(FRAME, True)
    for _ in range(27):
        assert recorder.push(FRAME, False) is None
    assert not recorder.frames


def test_recording_bounded_and_reset_cancels_partial_sentence():
    recorder = CommandRecorder()
    for _ in range(399):
        assert recorder.push(FRAME, True) is None
    assert len(recorder.push(FRAME, True)) == 400 * 960
    for _ in range(5):
        recorder.push(FRAME, True)
    recorder.reset()
    for _ in range(27):
        assert recorder.push(FRAME, False) is None


def test_invalid_frame_cancels_partial_sentence():
    recorder = CommandRecorder()
    for _ in range(5):
        recorder.push(FRAME, True)
    assert recorder.push(FRAME[:-1], True) is None
    for _ in range(27):
        assert recorder.push(FRAME, False) is None
