"""Fresh perception and SDK reachability checks before navigation/grasp handoff.

Numerical planning is read-only and never predicts physical collisions. The
workflow keeps the arms unchanged until physical parking and SDK admission.
Unity owns collision protection.
"""

import itertools
import copy
import json
import math
import time
import threading
from concurrent.futures import ThreadPoolExecutor
from queue import SimpleQueue
from types import SimpleNamespace

import numpy as np
import pinocchio as pin
import rclpy
import yaml
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from std_msgs.msg import String
from x2_arm.config import X2IKConfig
from x2_arm.native_solver import NativeX2ArmIKSolver
from x2_grasp.grasp_parameters import parse_ros_params_into_args, validate_parameters
from x2_grasp.grasp_constants import GRASP_X_REACHABLE
from x2_grasp.grasp_planner import plan_grasp, validate_target
from x2_grasp.msg import GroundingCommand
from x2_grasp.perception_coordinator import (
    TargetListener,
    GroundingResultListener,
    LocalizerStatusListener,
    acquire_grounding_target_with_retry,
)
from ..safety.stability import PhysicalStopObservation, control_is_stopped

from ..runtime.paths import config_directory
from ..navigation.parking_region import PARKING_HEADING_LIMIT, TABLE_FACING_TOLERANCE
from .head_search import HeadSearch, can_retry_view
from .grasp_profile import parameters_for_target

PROFILE = config_directory() / 'grasp'
TABLE_HEADINGS = {
    'cup': -math.pi / 2,
    'medicinebottle': -math.pi / 2,
    'medicinebox': -math.pi,
    'milk': 0.0,
}
# Fixed table layout from the navigation scene (ROS map coordinates).
# These bounds reject wrong-table detections; they never supply object poses.
TABLE_CENTERS = {
    'cup': (0.50, -2.387),
    'medicinebottle': (0.50, -2.387),
    'medicinebox': (-0.381, -1.75),
    'milk': (1.387, -1.75),
}


def require_detection_on_table(target, point):
    center = TABLE_CENTERS[target]
    if (
        len(point) != 3
        or not np.all(np.isfinite(point))
        or math.hypot(point[0] - center[0], point[1] - center[1]) > 0.55
    ):
        raise RuntimeError('视觉目标不在所选桌面，请重新观测')


def require_table_facing(target, yaw):
    heading = TABLE_HEADINGS[target]
    if not math.isfinite(yaw):
        raise RuntimeError('机器人桌面航向无效，禁止抓取')
    error = math.atan2(math.sin(yaw - heading), math.cos(yaw - heading))
    if abs(error) > TABLE_FACING_TOLERANCE:
        raise RuntimeError(f'机器人未正对目标桌面，禁止抓取（航向偏差 {math.degrees(error):.1f}°）')


class PlanningPaused(InterruptedError):
    """Refresh the stationary snapshot after a planning-boundary pause."""


def yaw_of(pose):
    q = pose.orientation
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class GraspHandoff:
    def __init__(self, node, initial):
        self.node = node
        self.initial = np.asarray(initial)
        self.main_thread = threading.get_ident()
        self.pending_records = SimpleQueue()
        self.settings = json.loads((PROFILE / 'handoff.json').read_text())
        parameters = {}
        for name in ('baseline.yaml', 'override.yaml'):
            parameters.update(
                yaml.load((PROFILE / name).read_text(), Loader=yaml.FullLoader)['/**'][
                    'ros__parameters'
                ]
            )
        overrides = [
            Parameter(k, value=list(v) if isinstance(v, tuple) else v)
            for k, v in parameters.items()
        ]
        self.logger = Node('grasp_handoff_readonly_planner', parameter_overrides=overrides)
        self.logger.get_logger().set_level(rclpy.logging.LoggingSeverity.ERROR)
        self.args = parse_ros_params_into_args(self.logger)
        validate_parameters(self.args)
        self.base_args = self.args
        self.solver = NativeX2ArmIKSolver(X2IKConfig.default_omnipicker())
        self.planner = SimpleNamespace(node=self.logger, solver=self.solver)
        self.target_listener = TargetListener(node, 'grounding', self.args.vector_topic)
        self.result_listener = GroundingResultListener(node, self.args.grounding_result_topic)
        self.localizer_listener = LocalizerStatusListener(node, self.args.localizer_status_topic)
        self.publisher = node.create_publisher(
            GroundingCommand, self.args.grounding_command_topic, 10
        )
        self.region_publisher = node.create_publisher(
            String, '/eldercare/navigation_executor/parking_region', 10
        )

    def record(self, kind, **values):
        n = self.node
        record = dict(
            wall=time.monotonic(),
            sim=n.physical_time(),
            topic='grasp_handoff',
            value=dict(
                kind=kind,
                episode_id=n.latest.get('competition', {}).get('episode_id'),
                session_id=n.latest.get('control', {}).get('session_id'),
                **values,
            ),
        )
        if threading.get_ident() != self.main_thread:
            self.pending_records.put(record)
            return
        self.write_record(record)

    def write_record(self, record):
        self.node.evidence.write(json.dumps(record, ensure_ascii=False) + '\n')
        self.node.evidence.flush()
        print('HANDOFF', json.dumps(record['value'], ensure_ascii=False), flush=True)

    def readonly(self, function, *args, pause_boundary=False):
        """Only the main thread spins ROS or writes event records.

        The worker owns the stationary target snapshot and numerical solver. It never
        publishes hardware commands and checks live cancellation between
        samples. Operator pause is applied after this numerical boundary.
        """
        try:
            self.pump_feedback()
            self.wait_for_feedback()
            self.guard()
            with ThreadPoolExecutor(max_workers=1, thread_name_prefix='grasp-readonly') as executor:
                future = executor.submit(function, *args)
                self.node.wait(
                    future.done, '只读抓取安全规划', self.settings['handoff_total_timeout_seconds']
                )
                result = future.result()
                self.pump_feedback()
                self.require_stationary_snapshot()
        finally:
            while not self.pending_records.empty():
                self.write_record(self.pending_records.get())
        if pause_boundary and getattr(self.node, 'pause_requested', False):
            self.node.pause_at_boundary()
            raise PlanningPaused('暂停后重新获取停车视觉')
        return result

    def guard(self):
        n = self.node
        if getattr(n, 'stop_requested', False):
            raise InterruptedError('任务已请求终止')
        if not n.healthy():
            raise RuntimeError('任务状态不再允许运动或规划')
        epoch = getattr(self, 'perception_epoch', None)
        if epoch is not None and epoch != getattr(n, 'localization_epoch', None):
            raise RuntimeError('localization epoch changed during grasp perception')
        control = n.latest.get('control', {})
        now = time.monotonic()
        reason = (
            'episode_changed'
            if control.get('episode_id') != self.episode
            else 'session_changed'
            if control.get('session_id') != self.session
            else 'control_stale'
            if now - n.received.get('control', 0.0) > 0.5
            else None
        )
        if reason is not None:
            self.record(
                'feedback_rejected',
                reason=reason,
                control_age_seconds=now - n.received.get('control', 0.0),
                odom_age_seconds=now - n.received.get('odom', 0.0),
                expected_episode_id=self.episode,
                expected_session_id=self.session,
                control_episode_id=control.get('episode_id'),
                control_session_id=control.get('session_id'),
                control_state=control.get('state'),
            )
            raise RuntimeError('停车检查反馈过期或回合已改变: ' + reason)
        if hasattr(self, 'handoff_started'):
            competition = n.latest['competition']
            elapsed = competition['elapsed_sec']
            if elapsed - self.handoff_started > self.settings['handoff_total_timeout_seconds']:
                raise RuntimeError('桌边调整预算耗尽')

    def pump_feedback(self):
        # Consume queued telemetry before a numerical worker judges the snapshot.
        deadline = time.monotonic() + 0.02
        for _ in range(256):
            rclpy.spin_once(self.node, timeout_sec=0.0)
            if time.monotonic() >= deadline:
                break
        self.last_spin = time.monotonic()

    def wait_for_feedback(self):
        """Wait without motion or numerical work; never relabel cached feedback."""

        def fresh():
            now = time.monotonic()
            return (
                0 <= now - self.node.received.get('control', 0.0) <= 0.5
                and self.node.latest.get('odom') is not None
                and 0 <= now - self.node.received.get('odom', 0.0) <= 0.5
            )

        deadline = time.monotonic() + 1.0
        while not fresh() and time.monotonic() < deadline:
            if getattr(self.node, 'stop_requested', False):
                raise InterruptedError('任务已请求终止')
            if not self.node.healthy():
                raise RuntimeError('任务状态不再允许运动或规划')
            if threading.get_ident() == self.main_thread:
                self.pump_feedback()
                if not fresh():
                    rclpy.spin_once(self.node, timeout_sec=0.01)
            else:
                time.sleep(0.005)
        if not fresh():
            self.guard()
            raise RuntimeError('只读规划期间里程计过期')

    def require_stationary_snapshot(self):
        self.wait_for_feedback()
        self.guard()
        if not control_is_stopped(self.node.latest.get('control', {})):
            raise RuntimeError('只读规划期间机器人未保持原物理停稳')
        actual = self.node.latest.get('odom')
        if actual is None or time.monotonic() - self.node.received.get('odom', 0.0) > 0.5:
            raise RuntimeError('只读规划期间里程计过期')
        p = actual.pose.pose
        delta = yaw_of(p) - self.reference_pose[2]
        if (
            np.linalg.norm(np.array([p.position.x, p.position.y]) - self.reference_pose[:2]) > 0.005
            or abs(math.atan2(math.sin(delta), math.cos(delta))) > 0.01
        ):
            raise RuntimeError('只读规划期间位姿变化，须重新获取视觉')

    def spin(self):
        if threading.get_ident() != getattr(self, 'main_thread', threading.get_ident()):
            self.require_stationary_snapshot()
            return
        # IK checks share one stationary snapshot. Pump lifecycle and heartbeat
        # callbacks at 50 Hz instead of once per numerical solver call.
        now = time.monotonic()
        if now - getattr(self, 'last_spin', 0.0) >= 0.02:
            # TF, images and telemetry arrive faster than 50 callbacks/s.
            # Drain a bounded burst so control freshness never depends on
            # the number of IK candidates in the current plan.
            self.pump_feedback()
            if getattr(self.node, 'pause_requested', False) and hasattr(
                self.node, 'pause_at_boundary'
            ):
                self.node.pause_at_boundary()
        self.wait_for_feedback()
        self.guard()

    def transform(self, parent, child, stamp):
        t = self.node.tf.lookup_transform(parent, child, stamp).transform
        q = t.rotation
        p = t.translation
        return pin.SE3(
            pin.Quaternion(q.w, q.x, q.y, q.z).normalized().matrix(), np.array([p.x, p.y, p.z])
        )

    def stopped(self):
        n = self.node
        observation = getattr(n, 'idle_stop_observation', None)
        if not isinstance(observation, PhysicalStopObservation):
            observation = PhysicalStopObservation()

        def ready():
            self.spin()
            observation.observe(n.received.get('control', 0.0), n.latest.get('control', {}))
            return observation.confirmed(time.monotonic())

        if hasattr(n, 'detail'):
            n.detail = '等待机器人停稳，检查抓取位置'
        n.wait(ready, '桌边原物理停稳', 15)

    def acquire(self, target):
        try:
            return self.acquire_stationary_frame(target)
        except RuntimeError as error:
            if not can_retry_view(error):
                raise
        if not hasattr(self, 'head_search'):
            self.head_search = HeadSearch(
                self.node, self.record, pump=self.pump_feedback, guard=self.guard
            )
        return self.head_search.retry(lambda: self.acquire_stationary_frame(target))

    def acquire_stationary_frame(self, target):
        for attempt in range(3):
            try:
                return self.acquire_frame(target)
            except RuntimeError as error:
                if not str(error).startswith('timeout: 视觉图像时刻TF'):
                    raise
                self.record('visual_frame_incomplete', attempt=attempt + 1, error=str(error))
                if attempt == 2:
                    raise
                self.spin()

    def acquire_frame(self, target):
        # Navigation completion and Unity feedback use independent DDS routes.
        # Drain already queued feedback before judging its original age limit.
        n = self.node
        self.spin()
        if hasattr(n, 'pause_at_boundary'):
            n.pause_at_boundary()
        self.stopped()
        self.guard()
        self.perception_epoch = getattr(n, 'localization_epoch', None)
        began = time.monotonic()

        def spin_once(_node, timeout_sec=0.1):
            rclpy.spin_once(n, timeout_sec=timeout_sec)
            self.spin()

        perception_args = copy.copy(self.args)
        canonical_target = self.args.target_catalog.normalize(target)
        if canonical_target is None:
            raise ValueError('unknown grasp target: ' + target)
        # A failed view advances the head scan instead of repeating the same image.
        perception_args.grounding_retry_attempts = 1
        source, xyz, frame, stamp = acquire_grounding_target_with_retry(
            n,
            canonical_target,
            self.publisher,
            self.target_listener,
            self.result_listener,
            self.localizer_listener,
            SimpleNamespace(spin_once=spin_once),
            perception_args,
            cancel_requested=lambda: not n.healthy(),
        )
        self.spin()
        self.record(
            'visual_received',
            target=target,
            source=source,
            frame=frame,
            image_stamp=stamp,
            vector=xyz,
            seconds=time.monotonic() - began,
        )
        # A stand-off observation is intentionally outside the arm workspace.
        # Apply the unchanged SDK target limits only to candidate grasp poses.
        if (
            frame != 'base_link'
            or len(xyz) != 3
            or not np.all(np.isfinite(xyz))
            or not 0.1 < float(xyz[0]) < 2.0
        ):
            raise RuntimeError('桌外视觉向量无效或超出RGB-D验证距离')
        sec, nanosec = stamp.split('.')
        sample_time = Time(seconds=int(sec), nanoseconds=int(nanosec))
        self.guard()
        minimum = getattr(getattr(n, 'joint_feedback', None), 'minimum_stamp', 0)
        if sample_time.nanoseconds < minimum:
            raise RuntimeError('visual frame predates localization epoch')
        age = (n.get_clock().now().nanoseconds - sample_time.nanoseconds) * 1e-9
        n.wait(
            lambda: n.tf.can_transform('map', frame, sample_time),
            '视觉图像时刻TF',
            2.0,
        )
        self.map_base = self.transform('map', frame, sample_time)
        self.world_target = self.map_base * np.asarray(xyz)
        if getattr(self, 'active_target_table', None) is not None:
            try:
                require_detection_on_table(self.active_target_table, self.world_target)
            except RuntimeError:
                self.record(
                    'wrong_table_detection_rejected',
                    target=target,
                    map_target=self.world_target.tolist(),
                )
                raise
        self.spin()

        body_time = None

        def base_frame_ready():
            nonlocal body_time
            self.spin()
            actual = n.latest.get('odom')
            if actual is None or not 0 <= time.monotonic() - n.received.get('odom', 0.0) < 0.5:
                return False
            stamp = Time.from_msg(actual.header.stamp)
            age = (n.get_clock().now().nanoseconds - stamp.nanoseconds) * 1e-9
            if not 0 <= age < 0.5 or stamp.nanoseconds < minimum:
                return False
            if not n.tf.can_transform('map', 'base_link', stamp):
                return False
            body_time = stamp
            return True

        n.wait(base_frame_ready, 'fresh matched base TF', 2.0)
        self.map_base = self.transform('map', 'base_link', body_time)
        self.reference_pose = np.array(
            [
                *self.map_base.translation[:2],
                math.atan2(self.map_base.rotation[1, 0], self.map_base.rotation[0, 0]),
            ]
        )
        self.reference_root_z = float(self.map_base.translation[2])
        self.record(
            'fresh_perception',
            target=target,
            source=source,
            frame=frame,
            image_stamp=stamp,
            base_measurement_ns=body_time.nanoseconds,
            age_seconds=age,
            frame_age_checks_enabled=False,
            vector=xyz,
            map_target=self.world_target.tolist(),
            pose=self.reference_pose.tolist(),
            seconds=time.monotonic() - began,
        )

    def base_at(self, pose):
        delta_yaw = pose[2] - self.reference_pose[2]
        rotation = pin.rpy.rpyToMatrix(0.0, 0.0, delta_yaw)
        old = np.array([*self.reference_pose[:2], self.reference_root_z])
        new = np.array([*pose[:2], self.reference_root_z])
        delta = pin.SE3(rotation, new - rotation @ old)
        return delta * self.map_base

    def check_pose(self, pose):
        self.spin()
        xyz = self.base_at(pose).inverse() * self.world_target
        validate_target(xyz.tolist(), 'base_link', 'parking candidate')
        grip_x = float(xyz[0]) - self.args.gripper_reach + self.args.grasp_x_offset

        def canceled():
            self.spin()
            return not self.node.healthy()

        plan = plan_grasp(
            self.planner,
            self.initial.tolist(),
            xyz.tolist(),
            self.args,
            'grounding',
            cancel_requested=canceled,
        )
        self.spin()
        if plan.side.value != 'right':
            raise RuntimeError('当前递送入口须验证右臂抓取候选')
        return dict(grip_x=grip_x, vector=xyz.tolist(), side=plan.side.value)

    def motion_model(self, start, goal):
        dx, dy = goal[0] - start[0], goal[1] - start[1]
        c, s = math.cos(goal[2]), math.sin(goal[2])
        fore, lat = c * dx + s * dy, -s * dx + c * dy
        name = 'forward' if abs(fore) >= abs(lat) else 'left' if lat > 0 else 'right'
        if name == 'forward' and fore < 0:
            raise RuntimeError('无通过标定的后退靠近动作')
        model = self.settings['stop_models'][name]
        if name == 'left':
            models = [model, *self.settings.get('left_motion_models', [])]

            def preference(m):
                error = abs(
                    fore - (m['drift_forward_per_lateral'] * abs(lat - m['tail'][1]) + m['tail'][0])
                )
                fits = error <= self.settings['navigation_stop_envelope_m']
                holds_heading = 'angular_bias' in m
                return not fits, not (fits and holds_heading), error

            model = min(models, key=preference)
        return model

    def navigation_model(self, start, goal):
        """Reject an uncalibrated approach before expensive native planning."""
        envelope = self.settings['navigation_stop_envelope_m']
        model = self.motion_model(start, goal)
        dx, dy = goal[0] - start[0], goal[1] - start[1]
        c, s = math.cos(goal[2]), math.sin(goal[2])
        fore, lat = c * dx + s * dy, -s * dx + c * dy
        if abs(lat) > abs(fore):
            ratio = model.get('drift_forward_per_lateral')
            if ratio is None:
                raise RuntimeError('侧移路径缺少完整漂移标定')
            tail = model['tail']
            expected = ratio * abs(lat - tail[1]) + tail[0]
            if abs(fore - expected) > envelope:
                raise RuntimeError('中转点不符合已标定纯侧移路径，须在宽敞区域重新定位')
        return model

    def region_corners(self, pose, forward_cap=0.035, yaw_half=0.06, lateral_half=0.025):
        base = self.base_at(pose)
        grip_x = (
            float((base.inverse() * self.world_target)[0])
            - self.args.gripper_reach
            + self.args.grasp_x_offset
        )
        half = [
            min(
                forward_cap,
                grip_x - (0.22 + self.settings['grasp_reach_margin_m']),
                0.36 - self.settings['grasp_reach_margin_m'] - grip_x,
            )
            - 0.001,
            lateral_half,
            yaw_half,
        ]
        # Rotation also changes forward reach for a lateral target.
        # Bound the complete region before running expensive SDK IK.
        while half[0] >= 0.015:
            corners = []
            for fore, lat, yaw in itertools.product(
                (-half[0], half[0]), (-half[1], half[1]), (-half[2], half[2])
            ):
                offset = pin.rpy.rpyToMatrix(0.0, 0.0, pose[2]) @ np.array([fore, lat, 0.0])
                corner = pose + np.array([offset[0], offset[1], yaw])
                corner_base = self.base_at(corner)
                reach = (
                    float((corner_base.inverse() * self.world_target)[0])
                    - self.args.gripper_reach
                    + self.args.grasp_x_offset
                )
                corners.append((corner, reach))
            if all(
                0.22 + self.settings['grasp_reach_margin_m']
                <= r
                <= 0.36 - self.settings['grasp_reach_margin_m']
                for _, r in corners
            ):
                break
            half[0] *= 0.5
        if half[0] < 0.015:
            raise RuntimeError('停车区域的航向变化后前伸余量不足')
        return half, corners

    def fit_lateral_candidates(self, candidates):
        """Fit forward position to measured lateral drift before SDK admission."""
        fitted = list(candidates)
        for model in self.settings.get('left_motion_models', []):
            if 'angular_bias' not in model:
                continue
            for pose in candidates:
                c, s = math.cos(pose[2]), math.sin(pose[2])
                dx, dy = pose[:2] - self.reference_pose[:2]
                forward, lateral = c * dx + s * dy, -s * dx + c * dy
                if lateral <= abs(forward):
                    continue
                expected = (
                    model['drift_forward_per_lateral'] * abs(lateral - model['tail'][1])
                    + model['tail'][0]
                )
                adjustment = expected - forward
                fitted.append(pose + np.array([c * adjustment, s * adjustment, 0.0]))
        # Different grip seeds can fit to the same calibrated approach.
        return list({tuple(np.round(pose, 9)): pose for pose in fitted}.values())

    def select_region(self, target, nominal):
        if hasattr(self.node, 'detail'):
            self.node.detail = '正在检查可抓取的停车位置'
        desired = np.asarray(nominal, dtype=float)
        candidates = []
        headings = (
            [nominal[2] + 0.16, nominal[2], nominal[2] - 0.12]
            if target == 'medicinebox'
            else [nominal[2], nominal[2] - 0.08, nominal[2] + 0.08]
        )
        if target in self.settings.get('heading_offsets_rad', {}):
            headings = [nominal[2] + v for v in self.settings['heading_offsets_rad'][target]]
        measured_heading = float(self.reference_pose[2])
        headings = [
            heading
            for heading in headings
            if abs(
                math.atan2(
                    math.sin(heading - measured_heading), math.cos(heading - measured_heading)
                )
            )
            <= PARKING_HEADING_LIMIT
        ]
        if all(
            abs(math.atan2(math.sin(v - measured_heading), math.cos(v - measured_heading))) > 1e-6
            for v in headings
        ):
            headings.append(measured_heading)
        for heading in headings:
            baseline = desired.copy()
            baseline[2] = heading
            base = self.base_at(baseline)
            vector = base.inverse() * self.world_target
            for grip_x in self.settings.get('grip_candidates', {}).get(target, [0.31, 0.33, 0.29]):
                for lateral in self.settings.get('lateral_candidates_m', {}).get(
                    target, [0.0, 0.03, -0.03, 0.06, -0.06]
                ):
                    correction = base.rotation @ np.array(
                        [
                            vector[0] - self.args.gripper_reach + self.args.grasp_x_offset - grip_x,
                            lateral,
                            0.0,
                        ]
                    )
                    pose = baseline.copy()
                    pose[:2] += correction[:2]
                    candidates.append(pose)
        candidates = self.fit_lateral_candidates(candidates)

        def candidate_rank(p):
            try:
                model = self.navigation_model(self.reference_pose, p)
                holds_heading = 'angular_bias' in model
            except RuntimeError:
                holds_heading = False
            return (
                abs(
                    math.atan2(math.sin(p[2] - measured_heading), math.cos(p[2] - measured_heading))
                )
                > 1e-6,
                not holds_heading,
                float(np.linalg.norm(p[:2] - desired[:2]))
                + abs(math.atan2(math.sin(p[2] - desired[2]), math.cos(p[2] - desired[2]))) * 0.12,
            )

        candidates.sort(key=candidate_rank)
        errors = []
        evaluated = 0
        for pose in candidates:
            if evaluated >= self.settings.get('max_planning_candidates', 6):
                break
            try:
                self.navigation_model(self.reference_pose, pose)
                half, _corners = self.region_corners(
                    pose,
                    self.settings.get('region_forward_half_width_m', {}).get(target, 0.035),
                    self.settings.get('region_yaw_half_width_rad', {}).get(target, 0.06),
                    self.settings.get('region_lateral_half_width_m', {}).get(target, 0.025),
                )
                evaluated += 1
                self.check_pose(pose)
                # The region bounds forward reach algebraically. Check SDK IK
                # at its center here and at the measured stop before grasping.
                # Solving eight hypothetical trajectories adds no execution proof.
                model = self.motion_model(self.reference_pose, pose)
                region = dict(
                    center=pose.tolist(),
                    half_width=half,
                    stop_tail_body=model['tail'],
                    approach_speed=model['speed'],
                    approach_forward_speed=model.get('forward_speed', 0.0),
                    calibration_source=model.get('calibration_source'),
                    validated_support_phases=model['validated_support_phases'],
                    support_tail_models=model.get('support_tail_models', {}),
                    timeout_seconds=self.settings['final_adjust_timeout_seconds'],
                )
                if 'angular_bias' in model:
                    region.update(
                        approach_angular_bias=model['angular_bias'],
                        approach_yaw_gain=model['yaw_gain'],
                    )
                self.record(
                    'parking_region_validated',
                    target=target,
                    region=region,
                    candidates_rejected=len(errors),
                    rejections=errors,
                    sdk_ik_checked=True,
                    collision_prediction_enabled=False,
                )
                return region
            except RuntimeError as error:
                rejection = dict(pose=pose.tolist(), error=str(error))
                errors.append(rejection)
                self.record('parking_candidate_rejected', target=target, **rejection)
                self.guard()
        self.record('no_reachable_parking_region', candidates=errors)
        raise RuntimeError('无可抓取的停车区域')

    def approach(self, target, nominal):
        n = self.node
        self.args = parameters_for_target(self.base_args, target, self.settings)
        self.episode = n.latest['competition']['episode_id']
        self.session = n.latest['control']['session_id']
        self.perception_epoch = None
        began = n.latest['competition']['elapsed_sec']
        self.handoff_started = began
        previous = None
        previous_distance = None
        for attempt in range(self.settings['final_adjust_max_attempts']):
            self.guard()
            elapsed = n.latest['competition']['elapsed_sec']
            if elapsed - began > self.settings['handoff_total_timeout_seconds']:
                raise RuntimeError('桌边调整预算耗尽')
            self.acquire(target)
            try:
                proof = self.readonly(self.check_pose, self.reference_pose)
            except RuntimeError as error:
                self.record('handoff_pose_requires_adjustment', attempt=attempt, error=str(error))
            else:
                self.record('handoff_ready', attempt=attempt, proof=proof, physical_stop=True)
                n.parking_pose = tuple(self.reference_pose)
                return
            if attempt:
                progress = previous_distance - np.linalg.norm(
                    self.reference_pose[:2] - previous[:2]
                )
                if progress < self.settings['final_adjust_min_progress_m']:
                    raise RuntimeError('桌边调整没有有效进展')
            while True:
                try:
                    region = self.readonly(self.select_region, target, nominal, pause_boundary=True)
                    break
                except PlanningPaused:
                    self.acquire(target)
            self.guard()
            competition = n.latest['competition']
            elapsed = competition['elapsed_sec']
            region['timeout_seconds'] = min(
                region['timeout_seconds'],
                self.settings['handoff_total_timeout_seconds'] - (elapsed - began),
            )
            if region['timeout_seconds'] < 5.0:
                raise RuntimeError('桌边调整预算耗尽')
            previous = np.asarray(region['center'])
            previous_distance = np.linalg.norm(self.reference_pose[:2] - previous[:2])
            n.parking_region = region
            try:
                from eldercare_delivery.msg import NavigationGoal

                if hasattr(n, 'detail'):
                    n.detail = '正在靠近可抓取位置'
                n.nav(tuple(region['center']), NavigationGoal.DIRECT)
            except PlanningPaused as error:
                self.record('parking_pause_replan', attempt=attempt, error=str(error))
            except RuntimeError as error:
                if 'parking region' not in str(error):
                    raise
                self.record('parking_replan', attempt=attempt, error=str(error))
            finally:
                n.parking_region = None
            self.acquire(target)
            try:
                proof = self.readonly(self.check_pose, self.reference_pose)
                self.record('handoff_ready', attempt=attempt, proof=proof, physical_stop=True)
                n.parking_pose = tuple(self.reference_pose)
                return
            except RuntimeError as error:
                self.record('fresh_handoff_rejected', attempt=attempt, error=str(error))
        raise RuntimeError('桌边调整次数耗尽')

    def select_entry_region(self, target, nominal):
        """Choose the grasp before entering the table row, independent of old goals.

        The camera supplies the target. Only the original SDK proves arm reach;
        the entry and its straight braking motion are checked separately.
        """
        heading = nominal[2]
        desired = np.asarray(nominal, dtype=float)
        rotation = pin.rpy.rpyToMatrix(0.0, 0.0, heading)
        candidates = []
        face_pose = np.array([*self.reference_pose[:2], heading])
        current_lateral = float((self.base_at(face_pose).inverse() * self.world_target)[1])
        choices = (-0.14, -0.18, -0.22) if target == 'medicinebox' else (-0.22, -0.18, -0.26)
        laterals = sorted(choices, key=lambda y: abs(y - current_lateral))
        for grip, lateral in itertools.product((0.31, 0.29, 0.27), laterals):
            baseline = desired.copy()
            vector = self.base_at(baseline).inverse() * self.world_target
            correction = self.base_at(baseline).rotation @ np.array(
                [
                    vector[0] - self.args.gripper_reach + self.args.grasp_x_offset - grip,
                    vector[1] - lateral,
                    0.0,
                ]
            )
            baseline[:2] += correction[:2]
            candidates.append(baseline)
        errors = []
        for pose in candidates:
            try:
                proof = self.check_pose(pose)
                for forward, lateral, yaw in (
                    (0.035, 0.06, 0.08),
                    (0.03, 0.04, 0.06),
                    (0.02, 0.025, 0.04),
                    (0.016, 0.015, 0.03),
                ):
                    try:
                        half, corners = self.region_corners(pose, forward, yaw, lateral)
                        for corner, _reach in corners:
                            self.check_pose(corner)
                        break
                    except RuntimeError:
                        half = None
                if half is None:
                    raise RuntimeError('候选中心可抓取，但缺少可停入的 SDK 可达余量')
                region = dict(
                    center=pose.tolist(),
                    half_width=half,
                    capture_policy='measured_forward',
                    approach_speed=0.20,
                    timeout_seconds=self.settings['final_adjust_timeout_seconds'],
                )
                entry = pose.copy()
                entry[:2] -= rotation[:2, 0] * 0.55
                self.record(
                    'entry_region_validated',
                    target=target,
                    region=region,
                    entry=entry.tolist(),
                    proof=proof,
                    sdk_corners_checked=8,
                    collision_prediction_enabled=False,
                )
                return region, entry.tolist()
            except RuntimeError as error:
                errors.append(dict(pose=pose.tolist(), error=str(error)))
                self.guard()
        self.record('no_reachable_entry_region', rejections=errors)
        raise RuntimeError('桌外规划未找到具有停车余量的可抓取区域')

    def admit_at_table(self, target):
        """Admit the actual stop, recovering a near-body SDK rejection by backing off."""
        n = self.node
        self.args = parameters_for_target(self.base_args, target, self.settings)
        self.episode = n.latest['competition']['episode_id']
        self.session = n.latest['control']['session_id']
        self.perception_epoch = None
        self.active_target_table = target
        if hasattr(self, 'handoff_started'):
            del self.handoff_started
        self.pump_feedback()
        self.wait_for_feedback()
        self.guard()
        require_table_facing(target, yaw_of(n.latest['odom'].pose.pose))
        recovery_attempts = 0
        requested_backoff = 0.0
        recovery_origin = None
        while True:
            self.acquire(target)
            require_table_facing(target, float(self.reference_pose[2]))
            if (
                recovery_origin is not None
                and math.dist(self.reference_pose[:2], recovery_origin) > 0.12
            ):
                raise RuntimeError('桌前近身恢复超过实际位移范围')
            try:
                proof = self.readonly(self.check_pose, self.reference_pose, pause_boundary=True)
            except PlanningPaused:
                self.record('table_admission_paused', target=target)
                continue
            except RuntimeError as error:
                near_body = any(reason in str(error) for reason in ('抓取点太靠近躯干', '近身极限'))
                if (
                    not near_body
                    or recovery_attempts >= self.settings['final_adjust_max_attempts']
                    or 0.10 - requested_backoff < 0.02 - 1e-6
                ):
                    raise RuntimeError(f'桌前实际停车位置未通过原 SDK 抓取检查：{error}') from error
                vector = self.base_at(self.reference_pose).inverse() * self.world_target
                grip_x = float(vector[0]) - self.args.gripper_reach + self.args.grasp_x_offset
                # Leave 5 cm beyond the SDK's near-body limit for the approach.
                distance = min(0.05, max(0.02, GRASP_X_REACHABLE[0] + 0.05 - grip_x))
                distance = min(distance, 0.10 - requested_backoff)
                x, y, yaw = self.reference_pose
                goal = (x - distance * math.cos(yaw), y - distance * math.sin(yaw), yaw)
                try:
                    self.readonly(self.check_pose, goal, pause_boundary=True)
                except PlanningPaused:
                    continue
                self.guard()
                if recovery_origin is None:
                    recovery_origin = tuple(self.reference_pose[:2])
                    self.handoff_started = n.latest['competition']['elapsed_sec']
                recovery_attempts += 1
                requested_backoff += distance
                self.record(
                    'near_body_backoff',
                    attempt=recovery_attempts,
                    sdk_error=str(error),
                    grip_x=grip_x,
                    distance_m=distance,
                    total_requested_m=requested_backoff,
                    goal=list(goal),
                )
                from eldercare_delivery.msg import NavigationGoal

                if hasattr(n, 'detail'):
                    n.detail = '抓取位置过近，正在后退并重新识别'
                n.nav(goal, NavigationGoal.GRASP_ADJUST)
                # A settled pulse proves progress, not exact arrival. Always
                # acquire a new visual/physical snapshot before admitting grasp.
                continue
            break
        n.parking_pose = tuple(self.reference_pose)
        self.record(
            'handoff_ready',
            attempt=recovery_attempts,
            proof=proof,
            physical_stop=True,
            direct_table_navigation=True,
        )


def approach_for_grasp(node, target, nominal, initial):
    if not hasattr(node, 'grasp_handoff'):
        node.grasp_handoff = GraspHandoff(node, initial)
    node.grasp_handoff.admit_at_table(target)
