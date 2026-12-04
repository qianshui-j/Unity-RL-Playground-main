"""Shared monotonic execution clock excluding explicitly paused simulator intervals."""

import threading
import time


class PauseClock:
    def __init__(self, source=time.monotonic):
        self._source = source
        self._lock = threading.Lock()
        self._paused_at = None
        self._excluded = 0.0

    @property
    def paused(self):
        with self._lock:
            return self._paused_at is not None

    def set_paused(self, paused):
        with self._lock:
            now = self._source()
            if paused and self._paused_at is None:
                self._paused_at = now
            elif not paused and self._paused_at is not None:
                self._excluded += now - self._paused_at
                self._paused_at = None

    def now(self):
        with self._lock:
            return (self._source() if self._paused_at is None else self._paused_at) - self._excluded
