"""Pure bounded continuous speech recorder. Input frames are 30 ms mono S16LE."""
from collections import deque


class CommandRecorder:
    """Continuous VAD segmentation with 300 ms pre-roll and 810 ms endpoint."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.frames = []
        self.pre = deque(maxlen=10)
        self.voiced = self.silence = 0

    def push(self, frame, speech):
        if len(frame) != 960:
            self.reset()
            return None
        if not self.frames:
            self.pre.append(frame)
            if not speech:
                return None
            self.frames = list(self.pre)
        else:
            self.frames.append(frame)
        if speech:
            self.voiced += 1
            self.silence = 0
        else:
            self.silence += 1
        if self.silence >= 27 or len(self.frames) >= 400:
            result = b"".join(self.frames) if self.voiced >= 5 else None
            self.reset()
            return result
        return None


def extract_microphone(data, mic_channels, ref_channels, channel):
    import numpy as np
    channels = mic_channels + ref_channels
    if not 0 <= channel < mic_channels or channels < 1 or len(data) % (channels * 2):
        raise ValueError("无效麦克风通道或交错 PCM 长度")
    return np.frombuffer(bytes(data), dtype="<i2").reshape(-1, channels)[:, channel].tobytes()
