"""Independent HAL microphone -> continuous VAD -> ASR PCM (no wake word)."""
import signal
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String
from aimdk_msgs.msg import AudioCapture, ProcessedAudioOutput
from .wake_buffer import CommandRecorder, extract_microphone
from .audio_gate import permits_audio


class RawWake(Node):
    def __init__(self):
        super().__init__("x2_raw_wake")
        import webrtcvad
        defaults = {"channel": 0,
                    "raw_topic": "/aima/hal/audio/capture", "output_topic": "/x2_fetch/raw_vad",
                    "require_task_idle": True, "require_localization": False,
                    "status_topic": "/x2_fetch/status"}
        for name, default in defaults.items():
            self.declare_parameter(name, default)
        value = lambda name: self.get_parameter(name).value
        self.vad = webrtcvad.Vad(2)
        self.recorder = CommandRecorder()
        self.pending = bytearray()
        self.channel = value("channel")
        self.gated = value("require_task_idle")
        self.require_localization = value("require_localization")
        self.listening = False
        self.last_status = 0.0
        self.audio_subscription = None
        self.last = 0.0
        self.count = self.utterances = 0
        self.format = None
        self.pub = self.create_publisher(ProcessedAudioOutput, value("output_topic"), 500)
        self.audio_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.set_listening(not (self.gated or self.require_localization))
        if self.gated or self.require_localization:
            state_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(String, value("status_topic"), self.status, state_qos)
            self.create_timer(0.25, self.check_status)
        self.create_timer(10.0, self.diagnostics)
        self.get_logger().info("音频前端已初始化；等待定位/任务允许后监听，无需唤醒词"
                               if self.require_localization else "直接语音识别已初始化，无需唤醒词")

    def reset(self):
        self.recorder.reset()
        self.pending.clear()

    def status(self, msg):
        self.last_status = time.monotonic()
        enabled = permits_audio(msg.data, require_task_idle=self.gated,
                                require_localization=self.require_localization)
        self.set_listening(enabled)

    def set_listening(self, enabled):
        if enabled != self.listening:
            self.reset()
            self.listening = enabled
            if enabled:
                self.audio_subscription = self.create_subscription(
                    AudioCapture, self.get_parameter("raw_topic").value, self.audio, self.audio_qos)
                self.get_logger().info("麦克风监听已开启：直接说取水指令即可")
            elif self.audio_subscription is not None:
                self.destroy_subscription(self.audio_subscription)
                self.audio_subscription = None
                self.get_logger().info("麦克风监听已暂停，已清空本句录音")

    def check_status(self):
        if self.listening and time.monotonic() - self.last_status > 3.0:
            self.set_listening(False)

    def diagnostics(self):
        self.get_logger().info(f"原始音频包={self.count}，完整语句={self.utterances}，允许监听={self.listening}")

    def audio(self, msg):
        if not self.listening:
            return
        self.count += 1
        fmt = (msg.mic_channels, msg.ref_channels, msg.info.sample_rate,
               msg.info.sample_format, msg.info.coding_format)
        if fmt[2] != 16000 or fmt[3] != "S16LE" or fmt[4].lower() != "pcm":
            if self.format != fmt:
                self.get_logger().error(f"不支持原始音频格式：{fmt}；需要16kHz S16LE PCM")
            self.format = fmt
            self.reset()
            return
        now = time.monotonic()
        if fmt != self.format or now - self.last > 0.5:
            self.reset()
        self.format, self.last = fmt, now
        try:
            self.pending.extend(extract_microphone(msg.data.data, fmt[0], fmt[1], self.channel))
        except ValueError as exc:
            self.get_logger().error(str(exc))
            self.reset()
            return
        while len(self.pending) >= 960:
            frame = bytes(self.pending[:960])
            del self.pending[:960]
            result = self.recorder.push(frame, self.vad.is_speech(frame, 16000))
            if result:
                self.utterances += 1
                self.get_logger().info("语句录音完成，交给 ASR 识别")
                chunks = [result[i:i+960] for i in range(0, len(result), 960)]
                for i, chunk in enumerate(chunks):
                    out = ProcessedAudioOutput()
                    out.stream_id = 0
                    out.audio_vad_state.value = 1 if i == 0 else 3 if i == len(chunks)-1 else 2
                    out.audio_data = list(chunk)
                    self.pub.publish(out)


def main():
    rclpy.init()
    node = None
    try:
        node = RawWake()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
