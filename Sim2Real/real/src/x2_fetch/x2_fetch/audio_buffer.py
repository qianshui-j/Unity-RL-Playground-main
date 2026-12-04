"""Bounded VAD utterances; never combine different microphone streams."""


class UtteranceBuffer:
    def __init__(self, stream_id=0):
        if stream_id < -1:
            raise ValueError("stream_id must be -1 (auto) or a nonnegative id")
        self.stream_id = stream_id
        self.clear()

    def clear(self):
        self.stream = None
        self.data = None
        self.started = 0.0

    def push(self, stream, vad, data, now):
        if self.stream_id >= 0 and stream != self.stream_id:
            return None
        if self.data is not None and now - self.started > 25:
            self.clear()
        if self.data is not None and stream != self.stream:
            return None
        if vad == 1:
            self.stream, self.data, self.started = stream, bytearray(), now
        if self.data is None:
            return None
        self.data.extend(data)
        if len(self.data) > 16000 * 2 * 20:
            self.clear()
            return None
        if vad == 3:
            result = bytes(self.data)
            self.clear()
            # Mono S16LE needs complete 16-bit samples.
            return result if result and len(result) % 2 == 0 else None
        return None
