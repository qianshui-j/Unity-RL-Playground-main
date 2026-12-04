"""Explicit simulation-clock reset handling, including older ROS Humble tf2."""

from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from tf2_ros import Buffer


class ClockAwareBuffer(Buffer):
    def __init__(self, node, on_clock_jump=None):
        super().__init__(node=node)
        self._on_clock_jump = on_clock_jump
        self.clock = node.get_clock()
        # Humble's Buffer(node=...) only creates the frame-graph service; it
        # does not register the automatic rewind callback in later releases.
        self._simulation_jump_handle = self.clock.create_jump_callback(
            JumpThreshold(
                min_forward=None,
                min_backward=Duration(nanoseconds=-1),
                on_clock_change=True,
            ),
            post_callback=self._clear_after_clock_jump,
        )

    def _clear_after_clock_jump(self, _jump):
        self.clear()
        if self._on_clock_jump is not None:
            self._on_clock_jump()
