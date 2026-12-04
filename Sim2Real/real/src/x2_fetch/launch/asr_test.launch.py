"""Standalone speech recognition and spoken reply, without navigation."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, LogInfo, TimerAction, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from x2_fetch.wake_launch import defaults as wake_defaults, process as wake_process
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def _start(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)
    model = Path(value("asr_model")).expanduser().resolve()
    # Preserve the venv symlink path; resolving it selects system Python.
    backend = value("asr_backend")
    python_value = value("asr_python") or (str(Path.home() / ".venvs/x2-fetch-asr/bin/python")
                                          if backend == "vosk" else "/usr/bin/python3")
    python = Path(python_value).expanduser().absolute()
    if backend == "vosk" and not (model / "am/final.mdl").is_file():
        raise RuntimeError(f"缺少中文模型，请指定 asr_model:=模型目录：{model}")
    if not python.is_file():
        raise RuntimeError(f"请指定可用的 asr_python:=解释器：{python}")
    config = Path(value("credential_config")).expanduser().resolve()
    if backend == "doubao" and not config.is_file():
        raise RuntimeError("credential_config 必须指向现有抓取配置（仅用于读取 Key 来源和 base_url）")
    stream = int(value("mic_stream_id"))
    if stream < -1:
        raise RuntimeError("mic_stream_id 必须是 -1（自动）或非负整数")
    reply_enabled = value("reply_enabled").lower() == "true"
    status_topic = "/x2_asr_test/status"
    wake = wake_process(value, "/x2_asr_test/raw_vad", reply_enabled, status_topic)
    input_topic = "/x2_asr_test/raw_vad" if wake is not None else value("audio_topic")
    process = ExecuteProcess(cmd=[str(python), "-m", "x2_fetch.audio_asr", "--ros-args",
        "-r", "__node:=x2_asr_test", "-p", f"model_path:={model}",
        "-p", f"backend:={backend}", "-p", f"credential_config:={config}",
        "-p", f"ark_model:={value('ark_model')}",
        "-p", f"require_task_idle:={str(reply_enabled).lower()}", "-p", f"status_topic:={status_topic}", "-p", f"stream_id:={stream}",
        "-p", f"audio_topic:={input_topic}",
        "-p", f"text_topic:={value('text_topic')}",
        "-p", f"keyword_topic:={value('keyword_topic')}",
        "-p", "keywords:=[厨房, 水, 拿, 取, 带]"], output="screen")
    actions = [LogInfo(msg=f"交互测试：{backend}，回复={reply_enabled}，不启动导航；直接说‘去厨房给我拿一瓶水’。"), process]
    reply_node = None
    if reply_enabled:
        reply_node = ExecuteProcess(cmd=["/usr/bin/python3", "-m", "x2_fetch.voice_reply", "--ros-args",
            "-p", f"text_topic:={value('text_topic')}", "-p", f"status_topic:={status_topic}",
            "-p", f"locations:={value('reply_locations')}"], output="screen")
        actions.append(reply_node)
    if wake is not None:
        actions.append(TimerAction(period=2.0, actions=[wake]))
    for child in [process] + ([wake] if wake is not None else []) + ([reply_node] if reply_node is not None else []):
        actions.append(RegisterEventHandler(OnProcessExit(target_action=child,
            on_exit=[EmitEvent(event=Shutdown(reason="语音进程退出"))])))
    return actions


def generate_launch_description():
    home = Path.home()
    args = {
        "asr_model": str(home / "models/vosk-model-small-cn-0.22"),
        "asr_python": "",
        "asr_backend": "doubao",
        "reply_enabled": "true",
        "reply_locations": "[厨房, 客厅, 卧室, 餐厅, 书房, 办公室]",
        "credential_config": str(Path(get_package_share_directory("x2_grasp")) / "config/unified_grasp.yaml"),
        "ark_model": "doubao-seed-2-1-lite-260915",
        "audio_topic": "/agent/process_audio_output",
        "mic_stream_id": "-1",
        "text_topic": "/x2_asr_test/text",
        "keyword_topic": "/x2_asr_test/keywords",
    }
    args.update(wake_defaults())
    return LaunchDescription([DeclareLaunchArgument(name, default_value=value,
                              **({"choices": ["doubao", "vosk"]} if name == "asr_backend" else
                                 {"choices": ["true", "false"]} if name == "reply_enabled" else {}))
                              for name, value in args.items()] + [OpaqueFunction(function=_start)])
