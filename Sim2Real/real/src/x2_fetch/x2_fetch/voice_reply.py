"""Standalone dialogue test: ASR text -> spoken acknowledgement, no motion APIs."""
import json
import signal
import threading
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from aimdk_msgs.srv import PlayTts
from .workflow import interaction_reply


class VoiceReply(Node):
    def __init__(self):
        super().__init__("x2_asr_test_reply")
        self.declare_parameter("text_topic", "/x2_asr_test/text")
        self.declare_parameter("status_topic", "/x2_asr_test/status")
        self.declare_parameter("locations", ["厨房", "客厅", "卧室", "餐厅", "书房", "办公室"])
        self.locations = self.get_parameter("locations").value
        if not self.locations or any(not name.strip() for name in self.locations):
            raise ValueError("locations 必须包含有效地点名称")
        if len(set(self.locations)) != len(self.locations):
            raise ValueError("locations 不应包含重复地点名称")
        self.lock = threading.RLock()
        self.phase, self.error = "idle", ""
        self.stopping = threading.Event()
        self.worker = None
        self.tts = self.create_client(PlayTts, "/aimdk_5Fmsgs/srv/PlayTts")
        self.status_pub = self.create_publisher(String, self.get_parameter("status_topic").value,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, self.get_parameter("text_topic").value, self.on_text, 10)
        self.create_timer(1.0, self.publish_status)
        self.publish_status()
        self.get_logger().info("交互测试已就绪：识别地点后回复确认；仅测试语音，不导航。地点=" + "、".join(self.locations))

    def publish_status(self):
        with self.lock:
            data = dict(stage=self.phase, error=self.error, interaction_only=True)
        if rclpy.ok():
            self.status_pub.publish(String(data=json.dumps(data, ensure_ascii=False)))

    def on_text(self, msg):
        with self.lock:
            if self.phase != "idle" or self.stopping.is_set():
                return
            try:
                reply = interaction_reply(msg.data, self.locations)
            except ValueError as exc:
                self.get_logger().warning(f"未回复：{exc}")
                return
            if not reply:
                return
            self.phase, self.error = "replying", ""
            self.publish_status()
            self.worker = threading.Thread(target=self.speak, args=(reply,), daemon=True)
            self.worker.start()

    def wait_response(self, future):
        deadline = time.monotonic() + 10.0
        while not future.done():
            if self.stopping.wait(0.03):
                return None
            if time.monotonic() > deadline:
                raise TimeoutError("等待确认播报响应超时")
        return future.result()

    def playback_guard(self, text, response):
        # PlayTts has no trace-specific completion callback in our SDK.
        # Old firmware returns duration=0: conservatively wait at 3 chars/sec.
        duration = response.tts_resp.estimated_duration / 1000.0 if response is not None else 0.0
        return min(30.0, max(duration, len(text) / 3.0) + 0.8)

    def speak(self, reply):
        try:
            # Allow the two listeners to apply the pause before sound begins.
            if self.stopping.wait(0.2):
                return
            if not self.tts.wait_for_service(timeout_sec=2.0):
                raise RuntimeError("官方PlayTts服务不可用，请检查agent的only_voice模式")
            request = PlayTts.Request()
            request.tts_req.text = reply
            request.tts_req.domain = "x2_asr_test"
            request.tts_req.trace_id = f"x2_asr_test_{time.time_ns()}"
            request.tts_req.priority_level.value = 4
            request.tts_req.is_interrupted = False
            self.get_logger().info(f"机器人回复：{reply}")
            response = self.wait_response(self.tts.call_async(request))
            if self.stopping.is_set():
                return
            if response is None or response.header.header.code != 0 or not response.tts_resp.is_success:
                detail = response.tts_resp.error_message if response is not None else "无响应"
                raise RuntimeError(f"确认语音播报失败：{detail}")
            self.stopping.wait(self.playback_guard(reply, response))
        except Exception as exc:
            self.error = str(exc)
            self.get_logger().error(self.error)
            # A timed-out request may still speak; avoid recording its immediate echo.
            self.stopping.wait(self.playback_guard(reply, None))
        finally:
            with self.lock:
                self.phase = "idle"
                self.publish_status()
            if not self.stopping.is_set():
                self.get_logger().info("已恢复监听，可继续说下一条指令")

    def close(self):
        self.stopping.set()
        if self.worker:
            self.worker.join(timeout=3.0)


def main():
    rclpy.init()
    node = None
    try:
        node = VoiceReply()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if node:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
