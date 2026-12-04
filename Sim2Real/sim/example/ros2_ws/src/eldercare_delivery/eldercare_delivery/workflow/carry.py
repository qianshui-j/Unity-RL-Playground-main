"""Keep the upper-body initial joint posture during loaded navigation."""

import time

from aimdk_msgs.msg import UpperBodyCommandArray
from rclpy.clock import Clock, ClockType

from .claw_hold import require_claw_hold


class CarryStabilizer:
    def __init__(self, node):
        from .delivery import INITIAL

        require_claw_hold(node)
        self.node = node
        self.arm_positions = tuple(INITIAL)
        self.sequence = 0
        self.next_diagnostic = 0.0
        self.publisher = node.create_publisher(UpperBodyCommandArray, '/mc/upper_body_command', 1)
        self.timer = node.create_timer(
            0.02, self.update, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )

    def update(self):
        node = self.node
        if not node.healthy():
            return
        require_claw_hold(node)
        measured = node.q()  # Fresh, measured AimDK joints remain a motion prerequisite.
        message = UpperBodyCommandArray()
        message.header.stamp = node.get_clock().now().to_msg()
        message.header.frame_id = 'base_link'
        message.header.sequence = self.sequence
        message.source = 'sdk_eldercare_delivery'
        message.hand_sub_mode = message.HAND_CLAW_OPEN_CLOSE
        message.head_pos = [0.0, 0.0]
        message.arm_pos = list(self.arm_positions)
        message.hand_pos = [0.0, 0.1]
        self.publisher.publish(message)
        self.sequence += 1
        node.last_arm_command = message.arm_pos
        now = time.monotonic()
        if now >= self.next_diagnostic:
            print(
                'CARRY_INITIAL_POSTURE',
                dict(
                    max_joint_error_rad=max(
                        abs(a - b) for a, b in zip(measured, self.arm_positions)
                    )
                ),
                flush=True,
            )
            self.next_diagnostic = now + 0.5

    def stop(self):
        self.node.destroy_timer(self.timer)
        self.node.destroy_publisher(self.publisher)
