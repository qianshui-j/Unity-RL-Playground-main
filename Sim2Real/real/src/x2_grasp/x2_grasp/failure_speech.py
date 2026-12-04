"""Turn grasp failure exceptions into short spoken Chinese prompts."""

from __future__ import annotations

_REPLACEMENTS = (
    ("command publisher watchdog deadline exceeded", "控制指令超时"),
    ("watchdog deadline exceeded", "控制指令超时"),
    ("generator already executing", "指令通道忙，请稍后重试"),
    ("Current arm state was outside the operational IK limits", "手臂姿态超限"),
    ("trajectory start was clamped before publishing", "轨迹起点被裁剪"),
    ("IK failed", "逆解失败"),
    ("IK success", "逆解成功"),
    ("Grasp Action", "抓取服务"),
    ("RuntimeError: ", ""),
    ("ValueError: ", ""),
    ("internal error: ", "内部错误，"),
)


def format_failure_speech(error: object, *, max_chars: int = 72) -> str:
    """Build a short TTS line for a grasp failure."""
    text = " ".join(str(error).strip().split())
    if not text:
        text = "未知错误"
    for source, target in _REPLACEMENTS:
        text = text.replace(source, target)
    text = text.replace("：", "，").replace(":", "，")
    if len(text) > max_chars:
        text = text[: max(1, max_chars - 1)].rstrip("，。;；, ") + "…"
    if not text.startswith("抓取失败"):
        text = f"抓取失败，{text}"
    if not text.endswith(("。", "！", "？", "…")):
        text += "。"
    return text
