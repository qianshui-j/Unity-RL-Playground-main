from x2_grasp.failure_speech import format_failure_speech


def test_format_failure_speech_translates_watchdog_timeout():
    spoken = format_failure_speech("command publisher watchdog deadline exceeded")
    assert spoken.startswith("抓取失败")
    assert "控制指令超时" in spoken
    assert spoken.endswith("。")


def test_format_failure_speech_truncates_long_messages():
    spoken = format_failure_speech("不可达" + ("很长" * 80))
    assert spoken.startswith("抓取失败")
    assert spoken.endswith("…") or spoken.endswith("…。") or "…" in spoken
    assert len(spoken) <= 80
