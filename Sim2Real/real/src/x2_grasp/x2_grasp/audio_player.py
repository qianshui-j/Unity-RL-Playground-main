"""Grasp announcement adapter built on the shared PCM player."""

from __future__ import annotations

from pathlib import Path
import time
import uuid

from x2_common import BlockingPcmPlayer, package_file

from .failure_speech import format_failure_speech
from .target_catalog import DEFAULT_TARGET_NAMES


class GraspAudioPlayer(BlockingPcmPlayer):
    """Resolve grasp announcement assets and play them through AIMDK."""

    def __init__(self, node, args):
        super().__init__(
            node,
            playback_topic=args.audio_playback_topic,
            package_name=args.audio_pkg_name,
            focus_priority=args.audio_focus_priority,
            chunk_ms=args.audio_chunk_ms,
            focus_response_topic=args.audio_focus_response_topic,
            focus_request_service=args.audio_focus_request_service,
            focus_release_service=args.audio_focus_release_service,
        )
        catalog = getattr(args, "target_catalog", None)
        if catalog is not None:
            configured_paths = {
                target: spec.pcm_path for target, spec in catalog.specs.items()
            }
        else:
            configured_paths = {
                target: getattr(args, f"{target}_pcm_path")
                for target in DEFAULT_TARGET_NAMES
            }
        self.pcm_paths = {
            target: self._resolve_pcm_path(path) if path else None
            for target, path in configured_paths.items()
        }
        self.default_pcm_path = self._resolve_pcm_path(
            getattr(args, "default_pcm_path", "grasp_complete.pcm")
        )
        self.announce_failures = bool(getattr(args, "announce_failures", True))
        self.tts_service = str(
            getattr(args, "tts_service", "/aimdk_5Fmsgs/srv/PlayTts")
        )
        self._tts_client = None

    @staticmethod
    def _resolve_pcm_path(path_value):
        return package_file(
            "x2_grasp",
            Path("audio") / Path(path_value).expanduser(),
            source_root=Path(__file__).resolve().parents[1],
        )

    def play(self, rclpy_mod, target):
        primary_path = self.pcm_paths[target]
        paths = [path for path in (primary_path, self.default_pcm_path) if path]
        paths = list(dict.fromkeys(paths))
        pcm = None
        errors = []
        for path in paths:
            try:
                pcm = path.read_bytes()
                if path == self.default_pcm_path and path != primary_path:
                    self.node.get_logger().warning(
                        f"using default completion audio for target={target}: {path}"
                    )
                break
            except OSError as error:
                errors.append(f"{path}: {error}")
        if pcm is None:
            raise RuntimeError(
                f"cannot read completion audio for {target}: {'; '.join(errors)}"
            )
        return super().play(rclpy_mod, pcm, stream_name=target)

    def announce_failure(self, rclpy_mod, error, *, wait: bool = True) -> str:
        """Speak a short Chinese failure reason through AimDK PlayTts."""
        text = format_failure_speech(error)
        if not self.announce_failures:
            return text
        from aimdk_msgs.msg import TtsPriorityLevel
        from aimdk_msgs.srv import PlayTts

        if self._tts_client is None:
            self._tts_client = self.node.create_client(PlayTts, self.tts_service)
        if not self._tts_client.wait_for_service(timeout_sec=2.0):
            raise RuntimeError(f"TTS service unavailable: {self.tts_service}")

        request = PlayTts.Request()
        request.header.header.stamp = self.node.get_clock().now().to_msg()
        request.tts_req.text = text
        request.tts_req.priority_level.value = TtsPriorityLevel.INTERACTION_L6
        request.tts_req.priority_weight = 100
        request.tts_req.domain = self.pkg_name
        request.tts_req.trace_id = uuid.uuid4().hex
        request.tts_req.is_interrupted = True

        future = self._tts_client.call_async(request)
        rclpy_mod.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        if not future.done() or future.result() is None:
            raise RuntimeError("TTS request timed out")
        response = future.result()
        if int(response.header.status.value) not in (0, 1):
            raise RuntimeError(
                f"TTS rejected: status={response.header.status.value} "
                f"message={response.header.message}"
            )
        if not response.tts_resp.is_success:
            raise RuntimeError(
                response.tts_resp.error_message
                or f"TTS failed with error_code={response.tts_resp.error_code}"
            )
        if wait:
            estimated_ms = int(response.tts_resp.estimated_duration or 0)
            if estimated_ms > 0:
                time.sleep(min(12.0, estimated_ms / 1000.0 + 0.2))
            else:
                # Rough Chinese speaking pace when duration is not reported.
                time.sleep(min(12.0, max(1.5, len(text) * 0.18)))
        return text
