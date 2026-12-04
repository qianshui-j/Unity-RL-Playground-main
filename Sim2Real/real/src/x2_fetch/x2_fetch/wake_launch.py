"""Shared launch configuration for independent continuous audio front end."""
from pathlib import Path
from launch.actions import ExecuteProcess


def defaults():
    home = Path.home()
    return {
        "audio_source": "raw",
        "raw_python": str(home / ".venvs/x2-fetch-asr/bin/python"),
        "raw_channel": "0",
        "raw_topic": "/aima/hal/audio/capture",
    }


def process(value, output_topic, gated, status_topic="/x2_fetch/status", require_localization=False):
    if value("audio_source") not in ("raw", "agent"):
        raise RuntimeError("audio_source 必须为 raw 或 agent")
    if value("audio_source") == "agent":
        return None
    for key in ("raw_python",):
        if not Path(value(key)).expanduser().is_file():
            raise RuntimeError(f"缺少 {key}: {value(key)}")
    return ExecuteProcess(cmd=[value("raw_python"), "-m", "x2_fetch.raw_wake", "--ros-args",
        "-p", f"channel:={int(value('raw_channel'))}", "-p", f"raw_topic:={value('raw_topic')}",
        "-p", f"status_topic:={status_topic}", "-p", f"output_topic:={output_topic}",
        "-p", f"require_localization:={str(require_localization).lower()}",
        "-p", f"require_task_idle:={str(gated).lower()}"],
        output="screen")
