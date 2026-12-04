"""Decide whether a task status permits receiving microphone audio."""
import json


def permits_audio(data, *, require_task_idle=True, require_localization=False):
    try:
        status = json.loads(data)
        if not isinstance(status, dict):
            return False
        if require_task_idle and status.get("stage") not in ("idle", "completed"):
            return False
        if require_localization and status.get("audio_enabled") is not True:
            return False
        return True
    except (ValueError, TypeError):
        return False
