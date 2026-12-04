"""AimDK PNC transport for the existing fetch state machine."""
import copy
import json
import math
import threading
import time

from aimdk_msgs.msg import PncTaskRequest, PncTaskResponse, TaskMasterState
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from pathlib import Path
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from dataclasses import dataclass
from x2_grasp.grasp_navigation import navigation_status, check_localization
from .workflow import Pose
from .navigation_parameters import validate_navigation, navigation_for_leg


@dataclass(frozen=True)
class NavigationResult:
    status: str
    message: str = ""
    vendor_status: int | None = None

    @property
    def succeeded(self):
        return self.status == 'success'


class OfficialNavigation:
    def __init__(self, node):
        self.node = node
        self.map_id = int(node.cfg['official_map_id'])
        self.speed, self.radius = node.cfg['official_max_speed'], node.cfg['official_target_radius']
        if self.map_id <= 0:
            raise ValueError('Official navigation requires map_id>0')
        validate_navigation(dict(max_speed=self.speed, target_radius=self.radius))
        navigation_for_leg(node.cfg, {}, returning=True)
        self.state = self.odom = None
        self.state_at = self.odom_at = 0.0
        self.map_verified_at = 0.0
        self.map_digest = json.loads(Path(node.cfg['official_manifest']).read_text())['map_sha256']
        self.pose = None
        self.stopped_samples = 0
        self.active = None
        self.result = None
        self.released_at = 0.0
        self.acked = False
        self.last_id = 0
        self.last_status = None
        self.lock = threading.RLock()
        event = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        request = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = node.create_publisher(PncTaskRequest, '/aima/te/pnc_task_request', request)
        self.subs = [node.create_subscription(TaskMasterState, '/task_master/state', self.on_state, event),
                     node.create_subscription(PncTaskResponse, '/aima/pnc/pnc_task_response', self.on_reply, event),
                     node.create_subscription(Odometry, '/slam/lidar_odom', self.on_odom, event)]
        self.subs.append(node.create_subscription(String, '/x2_official/status', self.on_map_status,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)))
        self.timer = node.create_timer(.1, self.update_ready)

    def on_state(self, msg):
        self.state, self.state_at = msg, time.monotonic()

    def on_map_status(self, msg):
        try:
            status = json.loads(msg.data)
            valid = (status.get('phase') in ('map_loaded','localized')
                     and status.get('map_id') == self.map_id
                     and status.get('map_sha256') == self.map_digest)
        except (ValueError, AttributeError):
            valid = False
        self.map_verified_at = time.monotonic() if valid else 0.0

    def on_odom(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        if (msg.header.frame_id != 'map'
                or not all(math.isfinite(v) for v in values)
                or not .99 <= sum(v*v for v in (q.x,q.y,q.z,q.w)) <= 1.01):
            self.stopped_samples = 0
            return
        pose = Pose(p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
        previous = self.odom
        if previous is not None:
            previous_stamp = previous.header.stamp.sec + previous.header.stamp.nanosec / 1e9
            dt = stamp - previous_stamp
            if dt <= 0:
                return  # Replayed odometry must not renew freshness or stopped evidence.
            yaw_delta = math.atan2(math.sin(pose.yaw-self.pose.yaw), math.cos(pose.yaw-self.pose.yaw))
            stopped = (dt > 0 and math.hypot(pose.x-self.pose.x, pose.y-self.pose.y)/dt < .03
                       and abs(yaw_delta)/dt < .05)
            self.stopped_samples = self.stopped_samples + 1 if stopped else 0
        self.odom, self.pose, self.odom_at = msg, pose, time.monotonic()

    def localization_issue(self, idle=False):
        if time.monotonic()-self.map_verified_at > 3.0:
            return '地图绑定状态无效或超过3秒未更新'
        if self.state is None or time.monotonic()-self.state_at > 2.5:
            return '官方任务状态缺失或超过2.5秒未更新'
        if self.pose is None or self.odom is None:
            return '缺少有效的map坐标系里程计位姿'
        try:
            check_localization(self.state, self.map_id, idle=idle)
        except RuntimeError as exc:
            return str(exc)
        return ''

    def localized(self, idle=False):
        return not self.localization_issue(idle=idle)

    def distance_to_active(self):
        pose, active = self.pose, self.active
        if pose is None or active is None:
            return 'unknown'
        p = active.target_pose.pose.position
        return f'{math.hypot(p.x-pose.x, p.y-pose.y):.3f}m'

    def update_ready(self):
        self.node.localized = self.localized()
        self.node.ready = self.node.localized and self.pub.get_subscription_count() > 0
        # No vendor velocity registration is used by this backend.

    def on_reply(self, msg):
        with self.lock:
            if self.active is None or self.result is not None:
                return
            if (msg.task_id, msg.map_id, msg.task_type) != (self.active.task_id, self.active.map_id, self.active.task_type):
                return
            previous_status, self.last_status = self.last_status, msg.task_status
            if previous_status != msg.task_status:
                self.node.get_logger().info(
                    f'PNC task={msg.task_id} status={previous_status}->{msg.task_status} '
                    f'distance={self.distance_to_active()}')
            if msg.task_status in (PncTaskResponse.TASK_STATUS_GOBAL_PATH_BLOCK,
                                   PncTaskResponse.TASK_STATUS_GOAL_BLOCK_CONTINUE):
                # 18 precedes a global replan; 30 may precede FINISHED for an
                # occupied goal within range. Neither is terminal success/failure.
                self.acked = True
                if previous_status != msg.task_status:
                    self.node.get_logger().warning(
                        f'官方导航继续处理(status={msg.task_status})，等待最终完成，沿用本次任务超时')
                return
            try:
                status = navigation_status(msg, self.active.task_id, self.active.map_id)
                if status is not None:
                    self.acked = True
                if status is True:
                    self.result = NavigationResult('success')
            except RuntimeError as exc:
                self.result = NavigationResult('failure', str(exc), msg.task_status)

    def navigate(self, waypoint, frame_id, timeout, control_check, *, navigation_options=None):
        if not self.node.cfg['execute']:
            return NavigationResult('failure', 'Official PNC execution disabled')
        if frame_id != 'map':
            return NavigationResult('failure', '官方导航目标必须在map坐标系')
        if not self.localized(idle=True):
            return NavigationResult('failure', '官方定位未就绪：' + self.localization_issue(idle=True))
        if not all(math.isfinite(v) for v in (waypoint.x, waypoint.y, waypoint.yaw)):
            return NavigationResult('failure', 'Non-finite destination')
        options = dict(max_speed=self.speed, target_radius=self.radius)
        if navigation_options is not None:
            options.update(validate_navigation(navigation_options))
        validate_navigation(options)
        with self.lock:
            req = PncTaskRequest()
            req.task_type, req.task_request, req.pnc_mode = 2, 1, 0
            self.last_id = max(time.time_ns()//1_000_000, self.last_id+1)
            req.task_id, req.map_id = self.last_id, self.map_id
            req.header.stamp = req.header.meas_stamp = self.node.get_clock().now().to_msg()
            req.header.frame_id = req.target_pose.header.frame_id = 'map'
            req.target_pose.header.stamp = req.header.stamp
            req.target_pose.pose.position.x, req.target_pose.pose.position.y = float(waypoint.x), float(waypoint.y)
            req.target_pose.pose.orientation.z = math.sin(waypoint.yaw/2)
            req.target_pose.pose.orientation.w = math.cos(waypoint.yaw/2)
            req.target_pose_radius, req.max_forward_speed = float(options['target_radius']), float(options['max_speed'])
            self.active, self.result, self.acked = req, None, False
            self.last_status = None
            control = control_check()
            if control or self.pub.get_subscription_count() == 0:
                self.active = None
                return NavigationResult('failure', control or 'Official PNC endpoint unavailable')
            self.node.get_logger().info(
                f'PNC START task={req.task_id} map={req.map_id} '
                f'pose=({waypoint.x:.6f},{waypoint.y:.6f},{waypoint.yaw:.6f}) '
                f'max_speed={req.max_forward_speed:.3f} target_radius={req.target_pose_radius:.3f} '
                f'distance={self.distance_to_active()}')
            self.pub.publish(req)  # START is sent once; never replay it after an ambiguous timeout.
        started = time.monotonic()
        while time.monotonic()-started < timeout:
            control = control_check()
            if control or not self.localized():
                reason = control or '官方定位状态失效：' + self.localization_issue()
                self.node.get_logger().warning(f'PNC task={req.task_id} end={reason} distance={self.distance_to_active()}')
                self.cancel_active()
                return NavigationResult('failure', reason)
            with self.lock:
                if self.result is not None:
                    result = self.result
                    self.node.get_logger().info(
                        f'PNC task={req.task_id} end={result.status} status={self.last_status} '
                        f'distance={self.distance_to_active()} reason={result.message}')
                    if result.succeeded:
                        self.active = None
                        self.released_at = time.monotonic()
                    else:
                        self.cancel_active()
                    return result
                if self.active is None:
                    return NavigationResult('canceled', 'Official navigation canceled')
                if not self.acked and time.monotonic()-started > 10:
                    break
            time.sleep(.05)
        self.node.get_logger().warning(
            f'PNC task={req.task_id} end=timeout acked={self.acked} '
            f'status={self.last_status} distance={self.distance_to_active()}')
        self.cancel_active()
        return NavigationResult('failure', '官方导航超时或未收到本次任务确认')

    def cancel_active(self):
        with self.lock:
            if self.active is None:
                return
            stop = copy.deepcopy(self.active)
            stop.task_request = 2
            for _ in range(3):
                stop.header.stamp = self.node.get_clock().now().to_msg()
                self.pub.publish(stop)
                time.sleep(.05)
            self.active = None
            self.released_at = time.monotonic()

    def destroy(self):
        self.cancel_active()
        self.node.destroy_timer(self.timer)
        for sub in self.subs:
            self.node.destroy_subscription(sub)
        self.node.destroy_publisher(self.pub)
