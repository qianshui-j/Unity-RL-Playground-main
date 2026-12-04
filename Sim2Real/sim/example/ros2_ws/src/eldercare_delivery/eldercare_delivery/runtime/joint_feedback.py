"""Read official AimDK joint states and Unity's actual hand opening feedback."""

import math
from aimdk_msgs.msg import DomainErrorState, HandType
from rclpy.time import Time
from x2_arm.config import ARM_POS_ORDER


HAND_STATE_TOPIC = '/aima/hal/joint/hand/state'
JOINT_STATE_TOPICS = {
    part + '_joints': '/aima/hal/joint/' + part + '/state'
    for part in ('head', 'arm', 'waist', 'leg')
}
JOINT_GROUPS = {
    'head_joints': ('head_yaw_joint', 'head_pitch_joint'),
    'arm_joints': ARM_POS_ORDER,
    'waist_joints': ('waist_yaw_joint', 'waist_pitch_joint', 'waist_roll_joint'),
    'leg_joints': tuple(
        side + '_' + joint + '_joint'
        for side in ('left', 'right')
        for joint in ('hip_pitch', 'hip_roll', 'hip_yaw', 'knee', 'ankle_pitch', 'ankle_roll')
    ),
}


class JointFeedbackUnavailable(RuntimeError):
    pass


def validate_joint_group(group, message):
    names = JOINT_GROUPS[group]
    if message.state.value != DomainErrorState.NONE:
        raise ValueError('AimDK joint group fault: ' + group)
    states = message.joints
    if len(states) != len(names) or {state.name for state in states} != set(names):
        raise ValueError('invalid AimDK joint group: ' + group)
    for state in states:
        if state.error_code != 0 or not all(
            math.isfinite(value) for value in (state.position, state.velocity, state.effort)
        ):
            raise ValueError('invalid AimDK joint state: ' + state.name)


def joint_positions(groups):
    positions = {}
    for group in JOINT_GROUPS:
        validate_joint_group(group, groups[group])
        positions.update((state.name, state.position) for state in groups[group].joints)
    return positions


class JointFeedback:
    def __init__(self):
        self.clear()

    def clear(self, minimum_stamp=0):
        self.pending = {}
        self.minimum_stamp = minimum_stamp
        self.last_sample = -1
        self.last_fault = -1
        self.groups = {}
        self.group_stamps = {}

    def record_fault(self, stamp):
        self.last_fault = max(stamp, self.last_fault)
        self.last_sample = max(stamp, self.last_sample)
        self.pending = {key: value for key, value in self.pending.items() if key > stamp}

    def reject(self, group, stamp):
        self.record_fault(stamp)
        self.groups.pop(group, None)
        self.group_stamps[group] = max(stamp, self.group_stamps.get(group, -1))
        self.pending.clear()

    def receive_group(self, group, message, now_nanoseconds):
        stamp = Time.from_msg(message.header.meas_stamp).nanoseconds
        previous = self.group_stamps.get(group, -1)
        if (
            stamp < self.minimum_stamp
            or stamp < previous
            or not 0 <= (now_nanoseconds - stamp) * 1e-9 < 0.5
        ):
            return False
        try:
            validate_joint_group(group, message)
        except ValueError:
            self.reject(group, stamp)
            raise
        if stamp == previous:
            return False
        self.groups[group] = message
        self.group_stamps[group] = stamp
        return True

    def receive(self, group, message, now_nanoseconds):
        stamp = Time.from_msg(message.header.meas_stamp).nanoseconds
        if (
            stamp < self.minimum_stamp
            or stamp < self.last_sample
            or not 0 <= (now_nanoseconds - stamp) * 1e-9 < 0.5
        ):
            return None
        try:
            validate_joint_group(group, message)
        except ValueError:
            self.reject(group, stamp)
            raise
        if stamp == self.last_sample:
            return None
        self.pending.setdefault(stamp, {})[group] = message
        while len(self.pending) > 32:
            del self.pending[min(self.pending)]
        if len(self.pending.get(stamp, {})) != len(JOINT_GROUPS):
            return None
        result = self.pending[stamp]
        self.last_sample = stamp
        self.pending = {key: value for key, value in self.pending.items() if key > stamp}
        return result


def hand_openings(message):
    openings = []
    for side in ('left', 'right'):
        states = getattr(message, side + '_hands')
        if getattr(message, side + '_hand_type').value != HandType.CLAW or len(states) != 1:
            raise ValueError('AimDK claw feedback unavailable: ' + side)
        state = states[0]
        if (
            state.faultcode != 0
            or state.state not in (0, 1, 2, 3)
            or not all(
                math.isfinite(value) and 0.0 <= value <= 1.0
                for value in (state.position, state.velocity, state.effort)
            )
        ):
            raise ValueError('invalid AimDK claw opening: ' + side)
        openings.append(state.position)
    return openings
