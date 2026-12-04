"""Measured MC translation with expiring commands and live swept-area checks."""
import math
import threading
import time
import uuid

import numpy as np
from aimdk_msgs.msg import McInputAction, McLocomotionVelocity, McCommonState, JointStateArray
from aimdk_msgs.srv import SetMcInputSource
from nav_msgs.msg import Odometry, OccupancyGrid
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from .workflow import Pose
from .visual_approach import MeasuredTravel
from .approach_profile import ApproachProfile
from .approach_clearance import LiveGrid


def rigid(position, q):
    x,y,z,w = q.x,q.y,q.z,q.w
    if not all(math.isfinite(v) for v in (position.x,position.y,position.z,x,y,z,w)) or abs(x*x+y*y+z*z+w*w-1)>.02:
        raise RuntimeError('TRANSFORM_INVALID: 位姿四元数无效')
    m = np.eye(4)
    m[:3,:3] = [[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
    m[:3,3] = (position.x,position.y,position.z)
    return m


def planar(m, tilt_tolerance=.2):
    if tilt_tolerance is not None and m[2,2] < math.cos(tilt_tolerance):
        raise RuntimeError('POSE_TILT: 身体倾角超出局部平移模型')
    return Pose(float(m[0,3]),float(m[1,3]),math.atan2(m[1,0],m[0,0]))


class VisualApproachController:
    def __init__(self, node):
        self.node = node
        self.purpose = 'align'
        self.profile = self.make_settings(node)
        self.source = 'x2.fetch.align.'+uuid.uuid4().hex[:12]
        self.samples = {}
        self.grid = None
        self.grid_error = '未收到实时障碍图'
        self.fault = ''
        self.cleanup_error = ''
        self.registered = self.streaming = self.owned = False
        self.acquiring = False
        self.acquire_deadline = 0.
        self.lock = threading.RLock()
        self.shutdown = threading.Event()
        self.lease = (0.,0.,0.)
        self.generation = 0
        self.loop_latency = 0.
        self.deadline = float('inf')
        self.motion_guard = None
        self.command_paused = False
        self.command_pauses = 0
        self.travel = MeasuredTravel(self.profile.odom_noise,self.profile.odom_speed_limit)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf,node)
        qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = node.create_publisher(McLocomotionVelocity,'/aima/mc/locomotion/velocity',1)
        self.client = node.create_client(SetMcInputSource,'/aimdk_5Fmsgs/srv/SetMcInputSource',
                                         callback_group=node.group)
        self.subs = []
        for key,kind,topic in [('odom',Odometry,self.profile.odom_topic),
                ('mc',McCommonState,'/aima/mc/common/state'),
                ('arm',JointStateArray,'/aima/hal/joint/arm/state')]:
            sample_qos = (QoSProfile(depth=getattr(self,'odom_queue_depth',1),
                                    reliability=ReliabilityPolicy.BEST_EFFORT)
                          if key == 'odom' else qos)
            self.subs.append(node.create_subscription(kind,topic,
                lambda msg,k=key:self.receive(k,msg),sample_qos,callback_group=node.group))
        # MC arbitrates input sources. Packets from an unselected source (e.g.
        # the continuous rc broadcast) do not imply ownership changed. Check
        # the selected source through McCommonState in health() instead.
        if self.profile.grid is None:
            kind = None
        elif self.profile.grid['type']=='grid_map':
            from grid_map_msgs.msg import GridMap
            kind = GridMap
        else:
            kind = OccupancyGrid
        if kind is not None:
            self.subs.append(node.create_subscription(kind,self.profile.grid['topic'],self.on_grid,qos,
                                                      callback_group=node.group))
        self.thread = threading.Thread(target=self.watchdog,name='x2-align-watchdog',daemon=True)
        self.thread.start()

    def make_settings(self, node):
        return ApproachProfile(node.cfg['approach_profile'])

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.sec+msg.header.stamp.nanosec/1e9

    def now(self):
        return self.node.get_clock().now().nanoseconds/1e9

    def receive(self,key,msg):
        stamp = self.stamp(msg)
        with self.lock:
            previous = self.samples.get(key)
            if previous is None or stamp > self.stamp(previous[0]):
                self.samples[key] = (msg,time.monotonic())

    def on_grid(self,msg):
        try:
            grid = LiveGrid.from_message(msg,self.profile)
            with self.lock:
                if self.grid is None or grid.stamp>self.grid.stamp:
                    self.grid,self.grid_error = grid,''
        except (ValueError,IndexError,TypeError,KeyError) as exc:
            with self.lock:
                self.grid,self.grid_error = None,str(exc)

    def sample(self,key):
        with self.lock:
            entry = self.samples.get(key)
        if (entry is None or time.monotonic()-entry[1]>self.profile.feedback_max_age
                or not 0<=self.now()-self.stamp(entry[0])<=self.profile.feedback_max_age):
            raise RuntimeError('FEEDBACK_STALE: '+key+'反馈缺失或过期')
        return entry[0]

    def local_pose(self, msg):
        if msg.header.frame_id != self.profile.odom_frame or not msg.child_frame_id:
            raise RuntimeError('ODOMETRY_FRAME: 局部里程计坐标系与配置不符')
        m = rigid(msg.pose.pose.position,msg.pose.pose.orientation)
        if msg.child_frame_id != 'base_link':
            t = self.tf.lookup_transform(msg.child_frame_id,'base_link',Time.from_msg(msg.header.stamp)).transform
            m = m @ rigid(t.translation,t.rotation)
        return planar(m, getattr(self.profile,'tilt_tolerance',.2))

    def poses(self):
        msg = self.sample('odom')
        local = self.local_pose(msg)
        return local,self.world_pose(),self.stamp(msg)

    def world_pose(self):
        world = self.tf.lookup_transform('map','base_link',Time())
        if not 0 <= self.now()-self.stamp(world) <= self.profile.feedback_max_age:
            raise RuntimeError('TRANSFORM_STALE: map 到 base_link 变换过期')
        return planar(rigid(world.transform.translation,world.transform.rotation))

    def navigation_guard(self):
        if self.purpose == 'retreat':
            return
        if self.node.navigator.active is not None or not self.node.navigator.localized(idle=True):
            raise RuntimeError('NAVIGATION_BUSY: 官方任务占用控制权或定位无效')

    def observation_guard(self):
        if self.purpose == 'retreat':
            return
        if self.purpose=='search':
            self.node.require_search_camera()
        else:
            observation = self.node.selected_observation()
            if observation is None or not 0<=self.now()-self.stamp(observation)<=self.profile.vision_max_age:
                raise RuntimeError('VISION_STALE: 所选瓶子的三维观测过期')

    def health(self,ownership=True):
        self.node.check()
        allowed_phase = ('search_approach' if self.purpose == 'search'
                         else 'visual_align' if self.purpose == 'align'
                         else 'post_grasp_retreat')
        if ownership and self.node.phase!=allowed_phase:
            raise RuntimeError('CONTROL_PHASE: 当前阶段禁止底盘微调')
        if self.cleanup_error:
            raise RuntimeError(self.cleanup_error)
        if self.fault:
            raise RuntimeError(self.fault)
        if time.monotonic() >= self.deadline:
            raise RuntimeError('TIME_BUDGET: 视觉微调时间预算耗尽')
        self.navigation_guard()
        self.observation_guard()
        mc = self.sample('mc')
        if mc.action_info.action_desc not in ('STAND_DEFAULT','LOCOMOTION_DEFAULT') or mc.action_info.status.value not in (100,200):
            raise RuntimeError('MODE_CHANGED: 微调时运控模式异常')
        if ownership and mc.input_source.name != self.source:
            raise RuntimeError('CONTROL_TAKEN: 已失去微调输入源控制权')
        with self.lock:
            vx,vy,_ = self.lease
        for value,bounds in ((vx,mc.speed_status.forward_bounds),(vy,mc.speed_status.lateral_bounds)):
            if not all(math.isfinite(v) for v in (bounds.min_value,bounds.max_value)) or not bounds.min_value<=value<=bounds.max_value:
                raise RuntimeError('SPEED_BOUNDS: 运控速度范围不允许本次平移')
        from x2_arm.config import ARM_POS_ORDER
        joints = self.sample('arm').joints
        if len(joints)!=14 or {j.name for j in joints}!=set(ARM_POS_ORDER) or any(
                j.error_code or not all(math.isfinite(v) for v in (j.position,j.velocity,j.effort)) for j in joints):
            raise RuntimeError('ARM_FAULT: 手臂状态缺失或有故障')

    def clearance(self,world,dx,dy):
        with self.lock:
            grid,error = self.grid,self.grid_error
        if grid is None:
            raise RuntimeError('CLEARANCE_MISSING: '+error)
        grid.require_clear(world,dx,dy,self.profile,self.now())

    def emit(self,vx,vy):
        if (vx or vy) and not self.node.cfg['execute']:
            raise RuntimeError('PREVIEW_ONLY: 预览模式禁止发送移动速度')
        msg = McLocomotionVelocity()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.source,msg.forward_velocity,msg.lateral_velocity = self.source,float(vx),float(vy)
        msg.angular_velocity = 0.
        self.pub.publish(msg)

    def pause_expired_command(self, generation):
        """Revoke stale RGB-D commands; only the producer can issue a new lease."""
        if not getattr(self, 'recover_expired_commands', False):
            return False
        with self.lock:
            if (not self.streaming or generation != self.generation
                    or not any(self.lease[:2]) or time.monotonic() <= self.lease[2]):
                return False
            overdue = time.monotonic()-self.lease[2]
            self.lease = (0., 0., 0.)
            self.command_paused = True
            self.command_pauses += 1
            try:
                self.emit(0., 0.)
            except Exception as exc:
                self.fault = f'COMMAND_STOP_FAILED: 过期指令零速发布失败：{exc}'
                raise
        self.log_motion('warning', f'MC续期暂停：已撤销过期速度并发零速 '
            f'overdue={overdue:.3f}s pauses={self.command_pauses}；等待新反馈与新计算')
        return True

    def watchdog(self):
        while not self.shutdown.wait(.02):
            try:
                with self.lock:
                    streaming = self.streaming
                    vx,vy,expiry = self.lease
                    generation = self.generation
                if not streaming:
                    continue
                if self.pause_expired_command(generation):
                    continue
                if getattr(self, 'command_paused', False):
                    # A paused producer cannot leave health/deadline failures
                    # unobserved merely because its outstanding lease is zero.
                    self.command_health()
                    if self.motion_guard is not None:
                        self.motion_guard()
                if vx or vy:
                    with self.lock:
                        if generation!=self.generation or not any(self.lease[:2]):
                            continue
                        if time.monotonic()>self.lease[2]:
                            raise RuntimeError(f'COMMAND_EXPIRED: 微调指令续期中断 (overdue={time.monotonic()-self.lease[2]:.3f}s, loop={self.loop_latency:.3f}s)')
                    self.command_health()
                    if self.motion_guard is None:
                        raise RuntimeError('CONTROL_INVALID: 缺少运动边界')
                    self.motion_guard()
                with self.lock:
                    # stop() may have revoked the lease while guards ran.
                    if self.streaming and generation==self.generation:
                        if self.fault or not any(self.lease[:2]):
                            vx=vy=0.
                        if (vx or vy) and time.monotonic()>self.lease[2]:
                            raise RuntimeError('COMMAND_EXPIRED: 检查耗时超过指令有效期')
                        self.emit(vx,vy)
            except Exception as exc:
                with self.lock:
                    if (not self.streaming or generation!=self.generation
                            or (not any(self.lease[:2]) and not getattr(self, 'command_paused', False))):
                        continue
                    self.fault = str(exc)
                    self.lease = (0.,0.,0.)
                    if self.streaming:
                        try:
                            self.emit(0.,0.)
                        except Exception:
                            pass  # The registered MC input timeout is the final fallback.

    def input_action(self,action):
        if not self.client.wait_for_service(timeout_sec=.5):
            raise RuntimeError('MC 输入源服务不可用')
        request = SetMcInputSource.Request()
        request.request.header.stamp = self.node.get_clock().now().to_msg()
        request.action.value = action
        request.input_source.name = self.source
        request.input_source.priority = self.profile.priority
        request.input_source.timeout = int(self.profile.input_timeout_ms)
        future = self.client.call_async(request)
        end = time.monotonic()+2.
        # Deliberately independent of node.check(): cancellation must still clean up.
        while not future.done() and time.monotonic()<end:
            time.sleep(.01)
        if not future.done():
            self.cleanup_error = 'CONTROL_RESULT_UNKNOWN: MC 输入源操作超时，禁止后续动作'
            raise RuntimeError('MC 输入源服务响应超时，结果未知')
        response = future.result()
        if response.response.header.code:
            raise RuntimeError('MC 输入源操作失败：'+str(response.response.header.code))

    def begin_motion(self):
        # ENABLE only admits this source to arbitration. MC switches sources
        # after an eligible NONZERO command, not after zero heartbeats.
        self.node.check()
        if self.registered or self.cleanup_error:
            raise RuntimeError('CONTROL_RELEASE_FAILED: 前次输入源释放未确认，禁止重新注册')
        # MC may retain the last selected name even after DELETE. A fresh name
        # prevents that cached name from confirming a later segment's ownership.
        self.source = 'x2.fetch.align.'+uuid.uuid4().hex[:12]
        self.registered = True
        self.owned = False
        self.input_action(McInputAction.INPUTACTION_ADD)
        self.node.check()
        self.input_action(McInputAction.INPUTACTION_ENABLE)
        self.node.check()
        state = self.sample('mc')
        with self.lock:
            self.generation += 1
            self.lease = (0.,0.,0.)
            self.command_paused = False
            self.command_pauses = 0
            self.acquire_deadline = time.monotonic()+2.
            self.acquiring = True
            self.streaming = True
        self.node.get_logger().info(f'MC申请控制权：source={self.source} priority={self.profile.priority} '
            f'当前source={state.input_source.name} priority={state.input_source.priority}；以受限首段指令触发仲裁')

    def command_health(self):
        if not self.acquiring:
            return self.health()
        # Pending commands use all normal feedback/mode/lease/path checks;
        # only ownership is pending until MC sees the first effective command.
        self.health(ownership=False)
        allowed_phase = ('search_approach' if self.purpose == 'search'
                         else 'visual_align' if self.purpose == 'align'
                         else 'post_grasp_retreat')
        if self.node.phase != allowed_phase:
            raise RuntimeError('CONTROL_PHASE: 当前阶段禁止底盘微调')
        state = self.sample('mc').input_source
        with self.lock:
            if not self.acquiring:
                return self.health()
            if state.name == self.source:
                self.owned = True
                self.acquiring = False
                self.node.get_logger().info(f'MC控制权已确认：source={self.source}')
                return
            # MC retains a timed-out source's name and priority. Those fields
            # cannot tell us whether rc (or another higher-priority source) is
            # still active. Let MC arbitrate our bounded pending commands; an
            # active higher-priority source wins and we time out below.
            # linkswarm is explicitly exclusive in the vendor arbitration rules.
            if state.name == 'linkswarm':
                raise RuntimeError(f'CONTROL_TAKEN: 当前输入源{state.name}优先级{state.priority}，未继续申请微调')
            if time.monotonic() >= self.acquire_deadline:
                raise RuntimeError('CONTROL_UNCONFIRMED: 已申请MC仲裁2秒但未确认微调控制权，停止并释放本源 '
                    f'(current={state.name} priority={state.priority} requested={self.source})')

    def retreat(self, distance, speed):
        """Issue a fixed reverse command before navigation takes control."""
        if not self.node.cfg['execute']:
            self.node.get_logger().info('预览模式：跳过抓取后退')
            return
        previous_purpose, previous_deadline = self.purpose, self.deadline
        previous_guard = self.motion_guard
        self.purpose = 'retreat'
        self.deadline = float('inf')
        self.motion_guard = lambda: None
        motion_error = None
        try:
            self.begin_motion()
            end = time.monotonic() + float(distance) / float(speed)
            while time.monotonic() < end:
                self.command_health()
                with self.lock:
                    command_speed = float(speed) if self.owned else min(float(speed), .04)
                    self.lease = (-command_speed, 0., time.monotonic()+self.profile.command_lease)
                time.sleep(.01)
        except BaseException as exc:
            motion_error = exc
            raise
        finally:
            try:
                self.finish_motion(motion_error)
            finally:
                self.purpose, self.deadline, self.motion_guard = previous_purpose, previous_deadline, previous_guard

    def prepare(self,deadline):
        self.deadline = deadline
        end = min(deadline,time.monotonic()+3.)
        error = None
        while time.monotonic()<end:
            try:
                self.health(ownership=False)
                local,world,stamp = self.poses()
                self.clearance(world,0.,0.)
                self.travel.update(local,stamp)
                return
            except Exception as exc:
                error = exc
                self.node.check()
                time.sleep(.03)
        raise RuntimeError(str(error or '微调准备超时'))

    def move(self,dx,dy,deadline,remaining):
        if not self.node.cfg['execute']:
            raise RuntimeError('PREVIEW_ONLY: 已完成站位预览，未发送实体微调指令')
        length = math.hypot(dx,dy)
        p = self.profile
        direction = p.direction(dx,dy,self.node.cfg['approach_max_speed'])
        margin = p.stopping_margin(direction)
        if length < max(direction['min_distance'],margin+p.position_tolerance):
            raise RuntimeError('STEP_TOO_SMALL: 剩余空间不足以容纳已标定的起步及停车距离')
        if length+2*p.odom_noise>remaining:
            raise RuntimeError('DISTANCE_BUDGET: 剩余实测路程预算不足')
        self.prepare(deadline)
        start,world,stamp = self.poses()
        self.clearance(world,dx,dy)
        ux,uy = dx/length,dy/length
        c,s = math.cos(start.yaw),math.sin(start.yaw)
        goal = Pose(start.x+c*dx-s*dy,start.y+s*dx+c*dy,start.yaw)
        begin_distance = self.travel.travelled
        last_map,last_local = world,start
        def guard():
            nonlocal last_map,last_local
            current,world,stamp = self.poses()
            # All progress and budget mutations are serialized with the watchdog.
            with self.lock:
                self.travel.update(current,stamp)
                delta = math.hypot(current.x-last_local.x,current.y-last_local.y)
                map_delta = math.hypot(world.x-last_map.x,world.y-last_map.y)
                if abs(map_delta-delta)>max(.08,4*p.odom_noise):
                    raise RuntimeError('LOCALIZATION_JUMP: 地图定位与局部里程计不一致')
                last_map,last_local = world,current
                travelled = self.travel.travelled-begin_distance
            yaw_error = math.atan2(math.sin(current.yaw-start.yaw),math.cos(current.yaw-start.yaw))
            if abs(yaw_error)>p.yaw_tolerance:
                raise RuntimeError('HEADING_DRIFT: 微调朝向偏差超限')
            ax,ay = c*(current.x-start.x)+s*(current.y-start.y),-s*(current.x-start.x)+c*(current.y-start.y)
            progress,cross = ax*ux+ay*uy,-ax*uy+ay*ux
            if abs(cross)>p.cross_track_tolerance or progress < -2*p.odom_noise:
                raise RuntimeError('PATH_DEVIATION: 微调偏离本段路径')
            if travelled+margin>=min(self.node.cfg['approach_step_limit'],remaining):
                raise RuntimeError('DISTANCE_BUDGET: 已到提前制动边界')
            # Remaining endpoint in the current body frame, including stopping tube.
            cc,ss = math.cos(current.yaw),math.sin(current.yaw)
            rx,ry = cc*(goal.x-current.x)+ss*(goal.y-current.y),-ss*(goal.x-current.x)+cc*(goal.y-current.y)
            self.clearance(world,rx,ry)
            return current,progress,math.hypot(goal.x-current.x,goal.y-current.y)
        self.motion_guard = guard
        progress_at = None
        last_progress = 0.
        motion_error = None
        try:
            self.begin_motion()
            while True:
                iteration_at = time.monotonic()
                self.command_health()
                _,progress,residual = guard()
                if residual<=margin+p.position_tolerance:
                    if not self.owned:
                        raise RuntimeError('CONTROL_UNCONFIRMED: 到达本段边界但未确认控制权')
                    break
                if self.owned:
                    if progress_at is None or progress-last_progress>2*p.odom_noise:
                        progress_at,last_progress = time.monotonic(),progress
                    if time.monotonic()-progress_at>p.startup_timeout:
                        raise RuntimeError('NO_PROGRESS: 微调没有产生有效位移')
                with self.lock:
                    if self.fault:
                        raise RuntimeError(self.fault)
                    self.lease = (direction['speed']*ux,direction['speed']*uy,time.monotonic()+p.command_lease)
                self.node.approach_progress = dict(direction=[round(ux,3),round(uy,3)],
                    travelled=round(self.travel.travelled,3),remaining=round(residual,3))
                self.loop_latency = time.monotonic()-iteration_at
                time.sleep(.02)
        except BaseException as exc:
            motion_error = exc
            raise
        finally:
            self.finish_motion(motion_error)
        if self.fault:
            raise RuntimeError(self.fault)
        end,_,stamp = self.poses()
        self.travel.update(end,stamp)
        moved = math.hypot(end.x-start.x,end.y-start.y)
        if moved<=2*p.odom_noise:
            raise RuntimeError('NO_PROGRESS: 微调结束但未产生有效位移')
        if self.travel.travelled-begin_distance+2*p.odom_noise>min(self.node.cfg['approach_step_limit'],remaining):
            raise RuntimeError('DISTANCE_BUDGET: 停车后实测路径超出预算')
        return moved

    def log_motion(self, level, message):
        try:
            getattr(self.node.get_logger(),level)(message)
        except Exception:
            pass  # Shutdown/logging failure must not prevent zero/release.

    def finish_motion(self, motion_error=None):
        # Revoke before logging so the watchdog cannot repeat a nonzero lease
        # while a slow logger or cleanup is running.
        with self.lock:
            self.generation += 1
            self.lease = (0.,0.,0.)
            self.command_paused = False
            self.acquiring = False
            fault = self.fault
            travelled = self.travel.travelled
            progress = dict(self.node.approach_progress)
        primary = str(motion_error) if motion_error is not None else fault
        self.log_motion('error' if primary else 'info',
            f'MC本段结束：source={self.source} reason={primary or "段内到位"} '
            f'watchdog_fault={fault or "none"} travelled={travelled:.3f}m progress={progress}')
        try:
            self.release()
        except Exception as cleanup:
            self.log_motion('error',f'MC清理错误：source={self.source} error={cleanup}')
            causes = [primary] if primary else []
            if self.fault and self.fault not in causes:
                causes.append(self.fault)
            if causes:
                raise RuntimeError('; '.join(causes)+f'; MC清理错误: {cleanup}') from cleanup
            raise
        finally:
            self.motion_guard = None
            if self.fault and self.fault != fault:
                self.log_motion('error',f'MC零速释放期间反馈错误：{self.fault}')

    def release(self):
        with self.lock:
            self.generation += 1
            self.lease = (0.,0.,0.)
            self.command_paused = False
            self.acquiring = False
        if not self.registered:
            return
        errors = []
        # Deliver zero commands for the configured window; no stationary sampling.
        end = time.monotonic()+self.profile.stop_hold
        while time.monotonic()<end:
            try:
                self.emit(0.,0.)
            except Exception as exc:
                if not errors:
                    errors.append(str(exc))
            try:
                current,_,stamp = self.poses()
                with self.lock:
                    self.travel.update(current,stamp)
            except Exception as exc:
                # Continue commanding zero even when feedback is lost.
                self.fault = self.fault or str(exc)
            time.sleep(.02)
        with self.lock:
            self.streaming=False
        acknowledgements = []
        for action in (McInputAction.INPUTACTION_DISABLE,McInputAction.INPUTACTION_DELETE):
            try:
                self.input_action(action)
                acknowledgements.append(action)
            except Exception as exc:
                errors.append(str(exc))
        self.owned=False
        released_at = self.now()
        end = time.monotonic()+1.
        confirmed = False
        observed_source = ''
        while time.monotonic()<end:
            try:
                state = self.sample('mc')
                if self.stamp(state)>released_at:
                    observed_source = state.input_source.name
                    confirmed=True
                    break
            except RuntimeError:
                pass
            time.sleep(.02)
        if not confirmed:
            errors.append('禁用/删除后缺少新的MC状态反馈')
        if errors:
            self.cleanup_error = 'CONTROL_RELEASE_FAILED: '+ '; '.join(errors)
            self.log_motion('error',f'MC释放未确认：source={self.source} '
                f'acknowledgements={acknowledgements} observed_source={observed_source} error={self.cleanup_error}')
            raise RuntimeError(self.cleanup_error)
        self.registered=False
        self.log_motion('info',f'MC释放已确认：source={self.source} disable=ok delete=ok '
            f'状态反馈source={observed_source}（允许保留最后源名）')

    def close(self):
        try:
            self.release()
        finally:
            self.shutdown.set()
            self.thread.join(timeout=1.)
            # Node owns ROS entity lifetime. close() still needs a live executor
            # for MC cleanup replies; destroying subscriptions here races with
            # its wait set. Node.destroy_node() runs after executor shutdown.
