"""Read ROS sensors and record task evidence without arranging test fixtures."""

import json
import time

import rclpy
from aimdk_msgs.msg import HandCommandArray, HandStateArray, JointCommandArray, JointStateArray
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformListener
from ..perception.image_qos import UNITY_IMAGE_QOS
from eldercare_delivery.navigation.tf_clock import ClockAwareBuffer
from .joint_feedback import (
    HAND_STATE_TOPIC,
    JOINT_STATE_TOPICS,
    JointFeedback,
    JointFeedbackUnavailable,
    hand_openings,
    joint_positions,
    validate_joint_group,
)


class SensorState(Node):
    def __init__(self, use_bench_time=False):
        super().__init__(
            'eldercare_delivery', parameter_overrides=[Parameter('use_sim_time', value=True)]
        )
        self.use_bench_time = use_bench_time
        self.latest = {}
        self.received = {}
        self.rgbd_frames = {}
        self.localization_epoch = None
        self.joint_feedback = JointFeedback()
        self.deferred_joint_states = {}
        self.deferred_joint_floor = {}
        self.joint_sample_receipts = {}
        self.joint_feedback_error = None
        self.tf = ClockAwareBuffer(self)
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(
            String, '/x2_sim/localization/state', self.receive_localization, 10
        )
        for key, topic in [
            ('competition', '/eldercare/competition/status'),
            ('bench', '/x2_sim/bench/state'),
            ('contacts', '/x2_sim/sensors/gripper_contacts'),
            ('claw_servo', '/x2_sim/gripper/servo_state'),
        ]:
            self.create_subscription(
                String, topic, lambda m, k=key: self.receive(k, json.loads(m.data)), 10
            )
        for key, typ, topic in [
            ('targets', PoseArray, '/eldercare/competition/target_poses'),
            ('odom', Odometry, '/odom'),
            ('rgb', Image, '/aima/hal/sensor/rgbd_head_front/rgb_image'),
            ('depth', Image, '/aima/hal/sensor/rgbd_head_front/depth_image'),
            ('rgb_camera_info', CameraInfo, '/aima/hal/sensor/rgbd_head_front/rgb_camera_info'),
            ('depth_camera_info', CameraInfo, '/aima/hal/sensor/rgbd_head_front/depth_camera_info'),
        ]:
            self.create_subscription(
                typ,
                topic,
                lambda m, k=key: self.receive(k, m),
                UNITY_IMAGE_QOS if typ is Image else qos_profile_sensor_data,
            )
        self.create_subscription(
            HandStateArray,
            HAND_STATE_TOPIC,
            lambda message: self.receive('hands', message),
            qos_profile_sensor_data,
        )
        for group, topic in JOINT_STATE_TOPICS.items():
            self.create_subscription(
                JointStateArray,
                topic,
                lambda message, group=group: self.receive_joint_states(group, message),
                QoSProfile(depth=8, reliability=ReliabilityPolicy.BEST_EFFORT),
            )
        self.create_timer(0.01, self.release_deferred_joint_states)

    def reject_joint_feedback(self, error):
        self.latest.pop('joints', None)
        self.received.pop('joints', None)
        detail = str(error)
        if detail != self.joint_feedback_error:
            self.get_logger().warning(detail)
        self.joint_feedback_error = detail

    def receive_joint_states(self, group, message):
        now = self.get_clock().now().nanoseconds
        stamp = Time.from_msg(message.header.meas_stamp).nanoseconds
        received_at = time.monotonic()
        if stamp < self.joint_feedback.minimum_stamp or not -0.5 < (now - stamp) * 1e-9 < 0.5:
            return
        try:
            validate_joint_group(group, message)
        except ValueError as error:
            self.joint_feedback.record_fault(stamp)
            snapshot = self.latest.get('joints')
            invalid_snapshot = (
                snapshot is not None
                and Time.from_msg(next(iter(snapshot.values())).header.meas_stamp).nanoseconds
                <= stamp
            )
            if stamp >= self.joint_feedback.group_stamps.get(group, -1):
                self.joint_feedback.reject(group, stamp)
                self.latest.pop(group, None)
                self.received.pop(group, None)
                invalid_snapshot = True
            if invalid_snapshot:
                self.reject_joint_feedback('AimDK joint state feedback rejected: ' + str(error))
            return
        if stamp <= self.deferred_joint_floor.get(group, -1):
            return
        if stamp > now:
            self.deferred_joint_states.setdefault((group, stamp), (message, received_at))
            pending = sorted(key for key in self.deferred_joint_states if key[0] == group)
            for key in pending[:-32]:
                self.deferred_joint_floor[group] = max(
                    key[1], self.deferred_joint_floor.get(group, -1)
                )
                del self.deferred_joint_states[key]
            return
        self.apply_joint_states(group, message, now, received_at)
        self.release_deferred_joint_states()

    def release_deferred_joint_states(self):
        now = self.get_clock().now().nanoseconds
        ready = sorted(
            (key for key in self.deferred_joint_states if key[1] <= now), key=lambda key: key[1]
        )
        for key in ready:
            message, received_at = self.deferred_joint_states.pop(key)
            self.apply_joint_states(key[0], message, now, received_at)

    def apply_joint_states(self, group, message, now, received_at):
        stamp = Time.from_msg(message.header.meas_stamp).nanoseconds
        self.joint_sample_receipts.setdefault(stamp, {}).setdefault(group, received_at)
        while len(self.joint_sample_receipts) > 32:
            del self.joint_sample_receipts[min(self.joint_sample_receipts)]
        try:
            updated = self.joint_feedback.receive_group(group, message, now)
        except ValueError:
            self.latest.pop(group, None)
            self.received.pop(group, None)
        else:
            if updated:
                self.receive(group, message, received_at)
        try:
            snapshot = self.joint_feedback.receive(group, message, now)
        except ValueError as error:
            self.reject_joint_feedback('AimDK joint state feedback rejected: ' + str(error))
            return
        if snapshot is None:
            return
        self.joint_feedback_error = None
        self.receive('joints', snapshot, max(self.joint_sample_receipts[stamp].values()))
        self.joint_sample_receipts = {
            key: value for key, value in self.joint_sample_receipts.items() if key > stamp
        }

    def measured_arm_positions(self):
        return SensorState._measured_group_positions(self, 'arm')

    def measured_head_positions(self):
        return SensorState._measured_group_positions(self, 'head')

    def _measured_group_positions(self, part):
        group = part + '_joints'
        if not 0 <= time.monotonic() - self.received.get(group, -float('inf')) < 0.5:
            raise JointFeedbackUnavailable(f'AimDK {part} feedback is stale')
        sample = self.latest[group]
        age = (
            self.get_clock().now().nanoseconds - Time.from_msg(sample.header.meas_stamp).nanoseconds
        ) * 1e-9
        if not 0 <= age < 0.5:
            raise JointFeedbackUnavailable(f'AimDK {part} measurement is stale')
        return {state.name: state.position for state in sample.joints}

    def wait_for_arm_positions(self, description, timeout=2.0):
        positions = None

        def ready():
            nonlocal positions
            try:
                positions = self.measured_arm_positions()
            except JointFeedbackUnavailable:
                return False
            return True

        self.wait(ready, description, timeout)
        return positions

    def measured_joint_positions(self):
        if not 0 <= time.monotonic() - self.received.get('joints', -float('inf')) < 0.5:
            raise JointFeedbackUnavailable('AimDK joint feedback is stale')
        sample = next(iter(self.latest['joints'].values()))
        stamp = Time.from_msg(sample.header.meas_stamp).nanoseconds
        age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
        if not 0 <= age < 0.5 or stamp <= self.joint_feedback.last_fault:
            raise JointFeedbackUnavailable('AimDK joint measurement is stale')
        return joint_positions(self.latest['joints'])

    def measured_hand_openings(self):
        if not 0 <= time.monotonic() - self.received.get('hands', -float('inf')) < 0.5:
            raise JointFeedbackUnavailable('AimDK hand feedback is stale')
        sample = self.latest['hands']
        stamp = Time.from_msg(sample.header.meas_stamp).nanoseconds
        age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
        if stamp < self.joint_feedback.minimum_stamp or not 0 <= age < 0.5:
            raise JointFeedbackUnavailable('AimDK hand measurement is stale')
        return hand_openings(sample)

    def wait_for_hand_openings(self, description, timeout=2.0):
        openings = None

        def ready():
            nonlocal openings
            try:
                openings = self.measured_hand_openings()
            except JointFeedbackUnavailable:
                return False
            return True

        self.wait(ready, description, timeout)
        return openings

    def wait_for_measured_configuration(self, description, timeout=2.0, accept=None):
        configuration = None
        pending = None

        def pending_is_fresh():
            if pending is None:
                return False
            _, sample_time, received_at, epoch = pending
            age = (self.get_clock().now().nanoseconds - sample_time.nanoseconds) * 1e-9
            return (
                0 <= age < 0.5
                and 0 <= time.monotonic() - received_at < 0.5
                and epoch == self.localization_epoch
                and sample_time.nanoseconds > self.joint_feedback.last_fault
            )

        def ready():
            nonlocal configuration, pending
            try:
                if not pending_is_fresh():
                    pending = None
                if pending is None:
                    positions = self.measured_joint_positions()
                    sample = next(iter(self.latest['joints'].values()))
                    sample_time = Time.from_msg(sample.header.meas_stamp)
                    pending = (
                        positions,
                        sample_time,
                        self.received['joints'],
                        self.localization_epoch,
                    )
                positions, sample_time, _, _ = pending
                positions = dict(positions)
                openings = self.measured_hand_openings()
            except JointFeedbackUnavailable:
                return False
            candidate = positions, openings, sample_time
            if accept is not None and not accept(candidate):
                return False
            if not pending_is_fresh():
                pending = None
                return False
            configuration = candidate
            return True

        self.wait(ready, description, timeout)
        return configuration

    def receive(self, key, message, received_at=None):
        if key == 'odom':
            state = self.latest.get('localization', {})
            minimum = state.get('located_stamp_sec', 0) * 10**9 + state.get(
                'located_stamp_nanosec', 0
            )
            if (
                state.get('state') != 'located'
                or time.monotonic() - self.received.get('localization', 0) > 1.0
                or message.header.frame_id != 'map'
                or message.child_frame_id != 'base_link'
                or Time.from_msg(message.header.stamp).nanoseconds < minimum
            ):
                return
        self.latest[key] = message
        self.received[key] = time.monotonic() if received_at is None else received_at
        if key in ('rgb', 'depth'):
            stamp = Time.from_msg(message.header.stamp).nanoseconds
            self.rgbd_frames.setdefault(stamp, {})[key] = message
            # Keep synchronized frames across slow CPU perception requests
            # at the production Player's 3Hz RGB-D rate.
            while len(self.rgbd_frames) > 32:
                del self.rgbd_frames[min(self.rgbd_frames)]

    def receive_localization(self, message):
        try:
            state = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if not isinstance(state, dict):
            return
        epoch = (state.get('session_id'), state.get('generation'))
        if epoch != self.localization_epoch:
            for key in ('odom', 'rgb', 'depth', 'targets', 'joints', 'hands', *JOINT_STATE_TOPICS):
                self.latest.pop(key, None)
                self.received.pop(key, None)
            self.rgbd_frames.clear()
            self.tf.clear()
            minimum = max(
                self.get_clock().now().nanoseconds,
                state.get('located_stamp_sec', 0) * 10**9 + state.get('located_stamp_nanosec', 0),
                state.get('generation_stamp_sec', 0) * 10**9
                + state.get('generation_stamp_nanosec', 0),
            )
            self.joint_feedback.clear(minimum)
            self.deferred_joint_states.clear()
            self.deferred_joint_floor.clear()
            self.joint_sample_receipts.clear()
        if state.get('state') != 'located':
            self.latest.pop('odom', None)
            self.received.pop('odom', None)
        self.localization_epoch = epoch
        self.receive('localization', state)

    def wait(self, predicate, description, timeout=15.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.03)
            if predicate():
                return
        raise RuntimeError(f'timeout: {description}')

    def service(self, name, request=None, expect_success=True):
        service_type = SetBool if isinstance(request, SetBool.Request) else Trigger
        client = self.create_client(service_type, name)
        try:
            if not client.wait_for_service(timeout_sec=10.0):
                raise RuntimeError(f'service unavailable: {name}')
            future = client.call_async(request if request is not None else Trigger.Request())
            self.wait(future.done, name)
            result = future.result()
            if result.success != expect_success:
                raise RuntimeError(f'{name}: {result.message}')
            return result.message
        finally:
            self.destroy_client(client)


class RuntimeObservation(SensorState):
    def __init__(self, output, use_bench_time=False):
        self.evidence = (output / 'events.jsonl').open('w')
        self.collect = False
        self.next_flush = 0.0
        self.motion = []
        self.observations = []
        self.base_observations = []
        self.hold_contexts = []
        self.contact_observations = []
        super().__init__(use_bench_time=use_bench_time)
        self.create_subscription(
            String,
            '/x2_sim/control/state',
            lambda m: self.receive('control', json.loads(m.data)),
            10,
        )
        self.create_subscription(
            String,
            '/x2_sim/planning/report',
            lambda m: self.receive('plan', json.loads(m.data)),
            10,
        )
        for key, topic in (
            ('held_context', '/x2_sim/grasp/held_context'),
            ('held_status', '/x2_sim/grasp/held_status'),
            ('manipulation', '/eldercare/manipulation_demo/status'),
        ):
            self.create_subscription(
                String,
                topic,
                lambda m, k=key: self.receive(k, json.loads(m.data)),
                QoSProfile(
                    depth=1,
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                ),
            )
        command_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
        for typ, topic in (
            (JointCommandArray, '/aima/hal/joint/arm/command'),
            (HandCommandArray, '/aima/hal/joint/hand/command'),
        ):
            self.create_subscription(
                typ, topic, lambda m: self.motion.append(time.monotonic()), command_qos
            )

    def physical_time(self):
        return (
            self.latest['bench']['sim_time']
            if self.use_bench_time and 'bench' in self.latest
            else self.get_clock().now().nanoseconds * 1e-9
        )

    def receive(self, key, message, received_at=None):
        super().receive(key, message, received_at)
        if not self.collect:
            return
        value = message
        if key == 'joints':
            value = {group: message_to_ordereddict(state) for group, state in message.items()}
        elif key == 'hands':
            value = message_to_ordereddict(message)
        elif key == 'targets':
            value = [[p.position.x, p.position.y, p.position.z] for p in message.poses]
        elif key not in (
            'bench',
            'competition',
            'contacts',
            'claw_servo',
            'control',
            'plan',
            'held_context',
            'held_status',
            'manipulation',
        ):
            return
        record = {
            'wall': self.received[key],
            'sim': self.physical_time(),
            'topic': key,
            'value': value,
        }
        if key == 'joints':
            record['source'] = JOINT_STATE_TOPICS
        elif key == 'hands':
            record['source'] = HAND_STATE_TOPIC
        self.evidence.write(json.dumps(record) + '\n')
        if record['wall'] >= self.next_flush:
            self.evidence.flush()
            self.next_flush = record['wall'] + 1.0
        collections = {
            'competition': self.observations,
            'bench': self.base_observations,
            'held_context': self.hold_contexts,
            'contacts': self.contact_observations,
        }
        if key in collections:
            collections[key].append(record)
