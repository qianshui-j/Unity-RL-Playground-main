"""Recover an empty RGB-D detection by changing the measured head view."""

import math

from aimdk_msgs.msg import UpperBodyCommandArray
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from ..runtime.joint_feedback import JointFeedbackUnavailable

HEAD_NAMES = ('head_yaw_joint', 'head_pitch_joint')
HEAD_LIMITS = (0.366, 0.3838)
SEARCH_VIEWS = (
    (0.0, 0.0),
    (0.16, 0.0),
    (-0.16, 0.0),
    (0.0, -0.18),
    (0.0, 0.18),
    (0.30, -0.18),
    (-0.30, -0.18),
    (0.30, 0.18),
    (-0.30, 0.18),
)


def can_retry_view(error):
    return any(
        reason in str(error)
        for reason in (
            'local detector found no target',
            'no valid depth near detection center',
            '视觉目标不在所选桌面',
        )
    )


class HeadSearch:
    def __init__(self, node, record, *, pump=lambda: None, guard=None):
        self.node, self.record, self.pump = node, record, pump
        self.guard = guard
        self.sequence = 0
        self.publisher = node.create_publisher(
            UpperBodyCommandArray,
            '/mc/upper_body_command',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
        )

    def check(self):
        self.pump()
        if getattr(self.node, 'stop_requested', False) or not self.node.healthy():
            raise InterruptedError('head search canceled')
        control = self.node.latest.get('control')
        if control is not None and control.get('hardware_ready') is not True:
            raise RuntimeError('head search hardware unavailable')
        if self.guard is not None:
            self.guard()

    def can_restore(self):
        try:
            self.check()
        except (RuntimeError, InterruptedError) as error:
            self.record('head_search_restore_skipped', error=str(error))
            return False
        return True

    def positions(self):
        self.check()
        try:
            return self.node.measured_head_positions()
        except JointFeedbackUnavailable:
            measured = None

        def ready():
            nonlocal measured
            self.check()
            try:
                measured = self.node.measured_head_positions()
            except JointFeedbackUnavailable:
                return False
            return True

        self.node.wait(ready, 'fresh head feedback', 2.0)
        return measured

    def move(self, target):
        self.check()
        if len(target) != 2 or any(
            not math.isfinite(value) or abs(value) > limit
            for value, limit in zip(target, HEAD_LIMITS)
        ):
            raise ValueError('search pose exceeds head joint limits')
        self.node.mode('STAND_DEFAULT')
        self.check()
        try:
            self.node.mode('HEAD_ONLY')
            self.check()
            tracked_stamp = None

            def tracked():
                nonlocal tracked_stamp
                self.check()
                try:
                    measured = self.node.measured_head_positions()
                except JointFeedbackUnavailable:
                    tracked_stamp = None
                    return False
                message = UpperBodyCommandArray()
                message.header.stamp = self.node.get_clock().now().to_msg()
                message.header.meas_stamp = message.header.stamp
                message.header.frame_id = 'torso_link'
                message.header.sequence = self.sequence
                self.sequence = (self.sequence + 1) & 0xFFFFFFFF
                message.source = 'sdk_head_search'
                message.head_pos = list(target)
                # HEAD_ONLY ignores arms/hands; the protocol keeps its fixed array.
                message.arm_pos = [0.0] * 14
                self.publisher.publish(message)
                velocities = {
                    state.name: state.velocity for state in self.node.latest['head_joints'].joints
                }
                head_ready = all(
                    abs(measured[name] - value) <= 0.025 and abs(velocities[name]) < 0.1
                    for name, value in zip(HEAD_NAMES, target)
                )
                if not head_ready:
                    tracked_stamp = None
                    return False
                if tracked_stamp is None:
                    tracked_stamp = self.node.get_clock().now().nanoseconds
                image = self.node.latest.get('rgb')
                return (
                    image is not None
                    and Time.from_msg(image.header.stamp).nanoseconds > tracked_stamp
                )

            self.node.wait(tracked, 'head search measured pose', 5.0)
            self.record(
                'head_search_pose',
                requested=list(target),
                measured=self.node.measured_head_positions(),
                image_stamp_ns=Time.from_msg(self.node.latest['rgb'].header.stamp).nanoseconds,
            )
        finally:
            if self.can_restore():
                self.node.mode('STAND_DEFAULT')

    def retry(self, acquire):
        self.check()
        measured = self.positions()
        original = tuple(measured[name] for name in HEAD_NAMES)
        found, last_error = False, None
        try:
            for pose in SEARCH_VIEWS:
                self.check()
                current = self.positions()
                if all(abs(current[name] - value) <= 0.02 for name, value in zip(HEAD_NAMES, pose)):
                    continue
                self.move(pose)
                if hasattr(self.node, 'detail'):
                    self.node.detail = '正在转头寻找物品'
                try:
                    result = acquire()
                    found = True
                    return result
                except RuntimeError as error:
                    if not can_retry_view(error):
                        raise
                    last_error = error
                    self.record('head_search_empty_view', requested=list(pose), error=str(error))
            raise RuntimeError('头部搜索未找到目标') from last_error
        finally:
            if not found and self.can_restore():
                restore = tuple(
                    max(-limit, min(limit, value)) for value, limit in zip(original, HEAD_LIMITS)
                )
                self.move(restore)
