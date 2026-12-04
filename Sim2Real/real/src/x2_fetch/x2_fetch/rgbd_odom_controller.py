"""RGB-D/odometry feedback with MC commands in an operator-cleared approach area.

No local collision-map assertion and no fabricated motion calibration. The shared
MC lease, ownership, feedback and release machinery remains active.
"""
from collections import deque
import math
import time

from tf2_ros import TransformException

from .visual_approach_controller import VisualApproachController
from .rgbd_odom_policy import RGBDOdomPolicy, interpolate_pose, target_in_body, target_in_odom


class RGBDOdomMCController(VisualApproachController):
    # Unlike latest-only health feedback, capture-time compensation needs the
    # intervening odometry samples even when the executor briefly falls behind.
    odom_queue_depth = 20
    recover_expired_commands = True

    def __init__(self, node):
        self.odom_history = deque(maxlen=600)
        self.fixed_target = None
        super().__init__(node)
        node.get_logger().info('视觉接近后端 rgbd_odom_mc：使用现场通道畅通前提，无需 approach_profile；'
                               '仅用 RGB-D/腿部里程计/MC 反馈，不依赖官方定位或地图 TF')

    def make_settings(self, node):
        return RGBDOdomPolicy(node.cfg)

    def navigation_guard(self):
        # The workflow finishes its outbound request before entering this mode.
        # Ownership is checked against live MC feedback,
        # not against the vendor task engine or global localization telemetry.
        pass

    def observation_guard(self):
        if self.purpose == 'search':
            super().observation_guard()
        # Initial capture uses the acknowledged pair from this selection session.
        # Once captured, the target is fixed in leg_odom; no live image age gate.

    def capture_target(self, deadline, observation=None):
        self.fixed_target = None
        self.capture_observation = observation if observation is not None else self.node.selected_snapshot_observation()
        current, target, xyz = self.prepare(deadline)
        self.fixed_target = target
        return current, xyz

    def receive(self, key, msg):
        super().receive(key, msg)
        if key == 'odom':
            stamp = self.stamp(msg)
            with self.lock:
                if not self.odom_history or stamp > self.odom_history[-1][0]:
                    self.odom_history.append((stamp, msg))

    def clearance(self, world, dx, dy):
        # The user selected this backend for a known clear area. Do not pretend
        # that an absent/uninterpreted vendor grid has been checked.
        pass

    def poses(self):
        self.sample('odom')  # Require a live stream as well as usable TF history.
        with self.lock:
            entries = list(reversed(self.odom_history))
        now = self.now()
        eligible, tf_error = 0, ''
        for stamp, msg in entries:
            # Use the common feedback-loss limit, without a second, stricter
            # 150ms cutoff. Never fall back to TF from an arbitrarily old pose.
            if not 0 <= now-stamp <= self.profile.feedback_max_age:
                continue
            eligible += 1
            try:
                local = self.local_pose(msg)
            except TransformException as exc:
                tf_error = str(exc)
                continue
            return local, None, stamp  # No map pose exists in this controller.
        age = now-entries[0][0] if entries else float('inf')
        raise RuntimeError('ODOMETRY_TF_SYNC: 有效反馈中尚无可用的同期身体 TF '
                           f'(latest_age={age:.3f}s candidates={eligible} tf_error={tf_error})')

    def visual_target(self, current):
        msg = getattr(self,'capture_observation',None)
        if msg is None:
            msg = self.node.selected_snapshot_observation()
        if msg is None or self.stamp(msg)<=0 or self.stamp(msg)>self.now():
            raise RuntimeError('VISION_ODOM_SYNC: 等待本次选择快照的有效图像时间')
        if msg.header.frame_id != 'base_link':
            raise RuntimeError('TARGET_FRAME: 初始物品位置必须在 base_link 坐标系')
        # Hold this one observed target while its corresponding odometry/TF
        # arrives. Re-reading newer images would perpetually outrun delayed odom.
        self.capture_observation = msg
        stamp = self.stamp(msg)
        with self.lock:
            entries = list(self.odom_history)
        # Use the closest transformable samples at their OWN source times. A
        # newer leg sample may precede its body TF; don't request a future TF
        # unnecessarily when an exact/nearby matching sample already exists.
        before = [entry for entry in entries if entry[0] <= stamp]
        after = [entry for entry in entries if entry[0] > stamp]
        near = []
        for candidates in (reversed(before), after):
            for t, m in candidates:
                if abs(t-stamp) > .15:
                    break
                try:
                    pose = self.local_pose(m)
                except TransformException:
                    continue
                near.append((t, pose))
                break
            if near and near[-1][0] == stamp:
                break
        # Interpolation requires <=150ms between samples; a lone sample must
        # be within 60ms of capture time. Missing body TF still stops motion.
        pose = interpolate_pose(near, stamp)
        xyz = (msg.vector.x, msg.vector.y, msg.vector.z)
        target = target_in_odom(xyz, pose)
        return target, target_in_body(target, current)

    def prepare(self, deadline):
        if self.purpose == 'search' or self.fixed_target is not None:
            return super().prepare(deadline)
        self.deadline = deadline
        end = min(deadline, time.monotonic()+self.node.cfg['grasp_ready_timeout'])
        error = '等待本次定位数据超时'
        while time.monotonic()<end:
            try:
                self.health(ownership=False)
                current, _, stamp = self.poses()
                target, xyz = self.visual_target(current)
                self.travel.update(current,stamp)
                return current, target, xyz
            except RuntimeError as exc:
                if not str(exc).startswith(('VISION_ODOM_SYNC','ODOMETRY_TF_SYNC','FEEDBACK_STALE')):
                    raise
                error = str(exc)
                self.node.check()
                time.sleep(.03)
        self.node.check()
        raise RuntimeError('APPROACH_CAPTURE_TIMEOUT: '+error)

    def move(self, dx, dy, deadline, remaining, *, target=None, lateral=False):
        if not self.node.cfg['execute']:
            raise RuntimeError('PREVIEW_ONLY: 预览模式禁止发送移动速度')
        p = self.profile
        direction = p.direction(dx, dy, self.node.cfg['approach_max_speed'], lateral=lateral)
        length = math.hypot(dx, dy)
        bound = min(self.node.cfg['approach_step_limit'], remaining)
        if length+p.distance_reserve > bound+1e-9:
            raise RuntimeError('DISTANCE_BUDGET: 本段没有保留路程余量')
        if self.purpose != 'search' and (target is None or len(target) != 3
                                       or not all(math.isfinite(v) for v in target)):
            raise RuntimeError('TARGET_INVALID: 缺少本段可抓取目标位置')
        self.prepare(deadline)
        start, _, _ = self.poses()
        if self.purpose != 'search' and self.fixed_target is None:
            raise RuntimeError('TARGET_NOT_CAPTURED: 尚未保存本次物品目标')
        begin_distance = self.travel.travelled
        ux, uy = dx/length, dy/length
        c, s = math.cos(start.yaw), math.sin(start.yaw)
        def guard():
            current, _, stamp = self.poses()
            with self.lock:
                self.travel.update(current, stamp)
                travelled = self.travel.travelled-begin_distance
            yaw = math.atan2(math.sin(current.yaw-start.yaw), math.cos(current.yaw-start.yaw))
            ax = c*(current.x-start.x)+s*(current.y-start.y)
            ay = -s*(current.x-start.x)+c*(current.y-start.y)
            progress = ax*ux+ay*uy
            if travelled >= bound-p.distance_reserve/2:
                raise RuntimeError('DISTANCE_BUDGET: 接近实际路程达到边界')
            residual = length-progress
            # Finish the planned translation using odometry progress. Grasp
            # geometry is evaluated from fresh RGB-D after stopping, not from
            # a forward-coordinate prediction during lateral body sway.
            return progress, residual, yaw, max(0.,self.now()-stamp)

        self.motion_guard = guard
        motion_error = None
        try:
            self.begin_motion()
            self.log_motion('info',f'MC速度策略：lateral={direction["constant_speed"]} '
                f'speed={direction["speed"]:.3f}m/s translation=({dx:.9f},{dy:.9f})')
            while True:
                iteration_at = time.monotonic()
                self.command_health()
                progress, residual, yaw, feedback_age = guard()
                if residual <= p.position_tolerance:
                    if not self.owned:
                        raise RuntimeError('CONTROL_UNCONFIRMED: 到达本段边界但未确认控制权')
                    break
                # Delayed odometry places the body behind its actual position.
                # Start slowing earlier for that delay and an outstanding lease;
                # this changes speed, not the data-validity or stopping conditions.
                brake_distance = max(.10, 2*direction['speed']*(feedback_age+p.command_lease))
                speed = min(direction['speed'], max(.04, direction['speed']*residual/brake_distance))
                # Pure lateral correction must stay above the base's reported
                # low-speed dead zone. Stop with zero at the existing endpoint;
                # forward/diagonal motion keeps its delayed-feedback braking.
                if direction['constant_speed']:
                    speed = direction['speed']
                if not self.owned:
                    speed = min(speed,.04)
                vx = speed*(math.cos(yaw)*ux+math.sin(yaw)*uy)
                vy = speed*(-math.sin(yaw)*ux+math.cos(yaw)*uy)
                with self.lock:
                    if self.fault:
                        raise RuntimeError(self.fault)
                    self.lease = (vx, vy, time.monotonic()+p.command_lease)
                    resumed = getattr(self, 'command_paused', False)
                    self.command_paused = False
                if resumed:
                    self.log_motion('info',f'MC续期恢复：已重新核对反馈并计算速度 '
                        f'vx={vx:.3f} vy={vy:.3f} remaining={residual:.3f}m')
                self.node.approach_progress.update(backend='rgbd_odom_mc',
                    travelled=round(self.travel.travelled, 3), remaining=round(residual, 3),
                    command_velocity=[round(vx, 3), round(vy, 3)])
                self.loop_latency = time.monotonic()-iteration_at
                time.sleep(.02)
        except BaseException as exc:
            motion_error = exc
            raise
        finally:
            self.finish_motion(motion_error)
        if self.fault:
            raise RuntimeError(self.fault)
        end, _, stamp = self.poses()
        self.travel.update(end, stamp)
        moved = math.hypot(end.x-start.x, end.y-start.y)
        if self.travel.travelled-begin_distance+2*p.odom_noise > bound:
            raise RuntimeError('DISTANCE_BUDGET: 结束后实测路径超出预算')
        return moved
