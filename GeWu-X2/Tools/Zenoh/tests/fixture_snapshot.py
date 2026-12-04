"""Bounded diagnostic snapshot reads shared by the native interface fixtures."""
import errno
import json
from pathlib import Path
import time


class FixtureSnapshot:
    def __init__(self, directory: Path):
        self.path = directory / "state.json"
        self.latest = None
        self.changed_at = 0.

    def read(self):
        for _ in range(10):
            try:
                value = json.loads(self.path.read_text(encoding="utf-8-sig"))
                if self.latest is None or value["real_time"] != self.latest["real_time"]:
                    self.changed_at = time.monotonic()
                self.latest = value
                break
            except FileNotFoundError:
                return None
            except json.JSONDecodeError:
                time.sleep(.002)
            except OSError as error:
                if error.errno != errno.ENODATA:
                    raise
                time.sleep(.002)
        return self.latest if time.monotonic() - self.changed_at <= .5 else None

    def matches(self, predicate):
        value = self.read()
        return value is not None and predicate(value)
