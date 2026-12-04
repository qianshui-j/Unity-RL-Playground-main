"""Doubao or optional Vosk transcription of official microphone PCM/VAD."""
import json
import signal
from pathlib import Path
from queue import Queue, Empty, Full
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String
from aimdk_msgs.msg import ProcessedAudioOutput
from .audio_buffer import UtteranceBuffer
from .audio_gate import permits_audio


class AudioASR(Node):
    def __init__(self):
        super().__init__("x2_fetch_audio_asr")
        self.declare_parameter("model_path", "")
        self.declare_parameter("text_topic", "/x2_fetch/asr_text")
        self.declare_parameter("stream_id", 0)
        self.declare_parameter("audio_topic", "/agent/process_audio_output")
        self.declare_parameter("require_task_idle", True)
        self.declare_parameter("require_localization", False)
        self.declare_parameter("status_topic", "/x2_fetch/status")
        self.declare_parameter("keywords", ["厨房", "水"])
        self.declare_parameter("keyword_topic", "/x2_fetch/asr_keywords")
        self.declare_parameter("backend", "vosk")
        self.declare_parameter("credential_config", "")
        self.declare_parameter("ark_model", "doubao-seed-2-1-lite-260915")
        self.declare_parameter("api_timeout", 30.0)
        backend = self.get_parameter("backend").value
        if backend == "doubao":
            from .doubao_asr import DoubaoTranscriber
            self.transcriber = DoubaoTranscriber(self.get_parameter("credential_config").value,
                                                self.get_parameter("ark_model").value,
                                                self.get_parameter("api_timeout").value)
            self.transcribe = self.transcriber.transcribe
        elif backend == "vosk":
            path = Path(self.get_parameter("model_path").value).expanduser()
            if not (path / "am" / "final.mdl").is_file():
                raise RuntimeError("请指定已下载的中文 Vosk 模型目录 asr_model:=...")
            try:
                from vosk import Model, KaldiRecognizer
            except ImportError as exc:
                raise RuntimeError("本地 ASR 需要 vosk，或使用 backend:=doubao") from exc
            self.model, self.recognizer_type = Model(str(path)), KaldiRecognizer
            self.transcribe = self.vosk_transcribe
        else:
            raise ValueError("backend 必须为 doubao 或 vosk")
        self.publisher = self.create_publisher(String, self.get_parameter("text_topic").value, 10)
        self.keyword_pub = self.create_publisher(String, self.get_parameter("keyword_topic").value, 10)
        self.buffer = UtteranceBuffer(self.get_parameter("stream_id").value)
        self.generation = 0
        self.gate_lock = threading.RLock()
        self.gated = self.get_parameter("require_task_idle").value
        self.require_localization = self.get_parameter("require_localization").value
        self.listening = False
        self.last_status = 0.0
        self.audio_subscription = None
        self.audio_messages = self.selected_messages = self.utterances = 0
        self.seen_streams = set()
        self.queue = Queue(maxsize=1)
        self.stopping = threading.Event()
        self.audio_qos = QoSProfile(depth=500, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.set_listening(not (self.gated or self.require_localization))
        state_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        if self.gated or self.require_localization:
            self.create_subscription(String, self.get_parameter("status_topic").value, self.status, state_qos)
            self.create_timer(0.25, self.check_status)
        self.create_timer(10.0, self.diagnostics)
        self.worker = threading.Thread(target=self.recognize, daemon=True)
        self.worker.start()
        self.get_logger().info(f"{backend} 已就绪，音频={self.get_parameter('audio_topic').value}，"
                               f"stream_id={self.buffer.stream_id}（-1=自动），"
                               f"文字={self.get_parameter('text_topic').value}")

    def diagnostics(self):
        if not self.listening:
            return
        if not self.audio_messages:
            self.get_logger().info("等待语音音频；raw 模式直接说话，无需唤醒；agent 模式使用原生唤醒")
        elif not self.selected_messages:
            self.get_logger().warning(f"收到音频流 {sorted(self.seen_streams)}，与指定 stream_id 不匹配")
        else:
            self.get_logger().info(f"音频包={self.audio_messages}，完整语句={self.utterances}，"
                                   f"已见 stream_id={sorted(self.seen_streams)}")

    def status(self, msg):
        self.last_status = time.monotonic()
        self.set_listening(permits_audio(msg.data, require_task_idle=self.gated,
                                        require_localization=self.require_localization))

    def set_listening(self, listening):
        with self.gate_lock:
            if listening == self.listening:
                return
            self.generation += 1
            self.buffer.clear()
            while True:
                try:
                    self.queue.get_nowait()
                except Empty:
                    break
            self.listening = listening
            if listening:
                self.audio_subscription = self.create_subscription(
                    ProcessedAudioOutput, self.get_parameter("audio_topic").value, self.audio, self.audio_qos)
                self.get_logger().info("语音识别监听已开启")
            elif self.audio_subscription is not None:
                self.destroy_subscription(self.audio_subscription)
                self.audio_subscription = None
                self.get_logger().info("语音识别监听已暂停，已丢弃待识别音频")

    def check_status(self):
        if self.listening and time.monotonic() - self.last_status > 3.0:
            self.set_listening(False)

    def audio(self, msg):
        if not self.listening:
            return
        self.audio_messages += 1
        self.seen_streams.add(msg.stream_id)
        if self.buffer.stream_id >= 0 and msg.stream_id != self.buffer.stream_id:
            return
        self.selected_messages += 1
        data = self.buffer.push(msg.stream_id, msg.audio_vad_state.value,
                                bytes(msg.audio_data), time.monotonic())
        if data is None:
            return
        self.utterances += 1
        try:
            self.queue.put_nowait((self.generation, data))
        except Full:
            self.get_logger().warning("识别仍在处理，忽略新语句")

    def vosk_transcribe(self, data):
        rec = self.recognizer_type(self.model, 16000)
        parts = []
        for start in range(0, len(data), 4000):
            if rec.AcceptWaveform(data[start:start + 4000]):
                parts.append(json.loads(rec.Result()).get("text", ""))
        parts.append(json.loads(rec.FinalResult()).get("text", ""))
        return "".join(parts)

    def recognize(self):
        while not self.stopping.is_set():
            try:
                generation, data = self.queue.get(timeout=0.2)
            except Empty:
                continue
            try:
                with self.gate_lock:
                    if not self.listening or generation != self.generation:
                        continue
                text = self.transcribe(data).replace(" ", "").strip()
                with self.gate_lock:
                    if not self.listening or generation != self.generation:
                        continue
                    if text:
                        self.get_logger().info(f"ASR：{text}")
                        self.publisher.publish(String(data=text))
                        keywords = [word for word in self.get_parameter("keywords").value if word and word in text]
                        self.get_logger().info(f"关键词：{'、'.join(keywords) if keywords else '未命中'}")
                        self.keyword_pub.publish(String(data=json.dumps(
                            dict(text=text, matched_keywords=keywords), ensure_ascii=False)))
                    else:
                        self.get_logger().info("本句识别结果为空，请靠近麦克风并清晰说出完整句子")
            except Exception as exc:
                self.get_logger().error(f"ASR 失败：{exc}")


def main():
    rclpy.init()
    node = AudioASR()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # launch and a terminal process group can both deliver Ctrl+C.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.stopping.set()
        node.worker.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
