"""Convert same-stamp Unity torso localization into measured base odometry."""

import copy
from collections import deque
import math
import time

from geometry_msgs.msg import Pose, TransformStamped, Twist, Vector3Stamped
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_pose, do_transform_vector3
from tf2_ros import TransformException


def base_odometry(message, torso_from_base):
    """Compose map<-torso<-base without dropping height, tilt or changing TF."""
    if message.header.frame_id != 'map' or message.child_frame_id != 'torso_link':
        return None
    output = copy.deepcopy(message)
    pose = output.pose.pose
    values = (
        pose.position.x,
        pose.position.y,
        pose.position.z,
        pose.orientation.x,
        pose.orientation.y,
        pose.orientation.z,
        pose.orientation.w,
    )
    if not all(math.isfinite(value) for value in values):
        return None

    norm = math.hypot(
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w
    )
    if not math.isfinite(norm) or norm < 1.0e-6:
        return None
    for axis in ('x', 'y', 'z', 'w'):
        setattr(pose.orientation, axis, getattr(pose.orientation, axis) / norm)

    if (
        torso_from_base.header.frame_id != 'torso_link'
        or torso_from_base.child_frame_id != 'base_link'
    ):
        return None
    transform = TransformStamped()
    transform.header = copy.deepcopy(message.header)
    transform.child_frame_id = 'torso_link'
    transform.transform.translation.x = pose.position.x
    transform.transform.translation.y = pose.position.y
    transform.transform.translation.z = pose.position.z
    transform.transform.rotation = copy.deepcopy(pose.orientation)
    extrinsic = Pose()
    extrinsic.position.x = torso_from_base.transform.translation.x
    extrinsic.position.y = torso_from_base.transform.translation.y
    extrinsic.position.z = torso_from_base.transform.translation.z
    extrinsic.orientation = copy.deepcopy(torso_from_base.transform.rotation)
    q = extrinsic.orientation
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if (
        not all(
            math.isfinite(v)
            for v in (extrinsic.position.x, extrinsic.position.y, extrinsic.position.z, norm)
        )
        or norm < 1e-6
    ):
        return None
    for axis in ('x', 'y', 'z', 'w'):
        setattr(q, axis, getattr(q, axis) / norm)
    output.pose.pose = do_transform_pose(extrinsic, transform)
    output.child_frame_id = 'base_link'
    output.twist.twist = Twist()
    return output


def measured_twist(previous, current, dt):
    """Differentiate measured base poses, expressing velocity in the current base."""
    result = Twist()
    if previous is None or dt <= 0:
        return result
    vector = Vector3Stamped()
    for axis in ('x', 'y', 'z'):
        setattr(
            vector.vector,
            axis,
            (getattr(current.position, axis) - getattr(previous.position, axis)) / dt,
        )
    inverse = TransformStamped()
    q = current.orientation
    inverse.transform.rotation.x = -q.x
    inverse.transform.rotation.y = -q.y
    inverse.transform.rotation.z = -q.z
    inverse.transform.rotation.w = q.w
    result.linear = do_transform_vector3(vector, inverse).vector
    p = previous.orientation
    # conjugate(previous) * current, choosing the shortest rotation.
    x = p.w * q.x - p.x * q.w - p.y * q.z + p.z * q.y
    y = p.w * q.y + p.x * q.z - p.y * q.w - p.z * q.x
    z = p.w * q.z - p.x * q.y + p.y * q.x - p.z * q.w
    w = p.w * q.w + p.x * q.x + p.y * q.y + p.z * q.z
    if w < 0:
        x, y, z, w = -x, -y, -z, -w
    length = math.sqrt(x * x + y * y + z * z)
    if length > 1e-12:
        scale = 2 * math.atan2(length, w) / (length * dt)
        result.angular.x, result.angular.y, result.angular.z = x * scale, y * scale, z * scale
    return result


class BaseOdometryInput:
    """Pair localization with same-stamp TF and differentiate within one epoch."""

    def __init__(self, buffer):
        self.buffer = buffer
        self.pending = deque(maxlen=4)
        self.previous = None
        self.last_stamp = 0

    def reset(self):
        self.pending.clear()
        self.previous = None
        self.last_stamp = 0

    def enqueue(self, message):
        self.pending.append((message, time.monotonic()))

    def drain(self):
        outputs = []
        while self.pending:
            message, received = self.pending[0]
            stamp = Time.from_msg(message.header.stamp)
            if stamp.nanoseconds <= self.last_stamp or time.monotonic() - received > 0.5:
                self.pending.popleft()
                continue
            try:
                extrinsic = self.buffer.lookup_transform('torso_link', 'base_link', stamp)
            except TransformException:
                break
            self.pending.popleft()
            output = base_odometry(message, extrinsic)
            if output is None:
                continue
            dt = (stamp.nanoseconds - self.last_stamp) * 1e-9
            output.twist.twist = measured_twist(self.previous, output.pose.pose, dt)
            outputs.append(output)
            self.previous = copy.deepcopy(output.pose.pose)
            self.last_stamp = stamp.nanoseconds
        return outputs
