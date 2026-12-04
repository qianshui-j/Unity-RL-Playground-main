"""AimDK SLAM controls, scene export, editor and RViz initial-pose adapter."""
import copy
import json
import math
import signal
import subprocess
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from aimdk_msgs.msg import TaskMasterState
from aimdk_msgs.srv import GetStoredMapByName
from geometry_msgs.msg import Pose, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray
from .official_map import export_map, world_to_pixel
from .robot_marker import make_markers


class OfficialSlam(Node):
    def __init__(self):
        super().__init__('x2_official_slam')
        defaults = dict(mode='localization', map_name='', scene_dir='',
                        map_root='/agibot/data/var/MapManagerModule', start_editor=False,
                        editor_port=8092, startup_timeout=30.0, save_timeout=120.0)
        self.cfg = {k: self.declare_parameter(k,v).value for k,v in defaults.items()}
        if self.cfg['mode'] not in ('mapping','save','export','localization'):
            raise ValueError('Unknown official SLAM mode')
        if not self.cfg['map_name'].strip() or any(c in self.cfg['map_name'] for c in ':\n\r/'):
            raise ValueError('Specify a nonempty map_name without colon, slash or newlines')
        if not self.cfg['scene_dir']:
            raise ValueError('Specify scene_dir for this official map')
        self.scene = Path(self.cfg['scene_dir']).expanduser().resolve()
        self.stop = threading.Event()
        self.operation = threading.Lock()
        self.state, self.state_at = None, 0.0
        self.manifest, self.editor = None, None
        self.mapping_started = self.save_sent = False
        self.localization_prompt_at = None
        self.worker = None
        self.group = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        event = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL)
        best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.command = self.create_publisher(String, '/integrated_command', latched)
        self.pose_pub = self.create_publisher(Pose, '/relocalization_pose', best_effort)
        self.map_pub = self.create_publisher(OccupancyGrid, '/x2_official/map', latched)
        self.marker_pub = self.create_publisher(MarkerArray, '/x2_official/robot_marker', 1)
        self.status_pub = self.create_publisher(String, '/x2_official/status', latched)
        self.client = self.create_client(GetStoredMapByName, '/aimdk_5Fmsgs/srv/GetStoredMapByName', callback_group=self.group)
        self.create_subscription(TaskMasterState, '/task_master/state', self.on_state, event, callback_group=self.group)
        self.create_subscription(Odometry, '/slam/lidar_odom', self.on_odom, event, callback_group=self.group)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initial_pose, 10, callback_group=self.group)
        self.create_service(Trigger, '/x2_official/save_map', self.on_save, callback_group=self.group)
        self.start_timer = self.create_timer(.5, self.start)
        self.status('starting')
        self.create_timer(1.0, self.publish_status)

    def publish_status(self):
        self.status_pub.publish(self.status_message)
        if (self.localization_prompt_at is not None
                and time.monotonic() >= self.localization_prompt_at):
            self.localization_prompt_at = None
            if json.loads(self.status_message.data)['phase'] == 'map_loaded':
                self.get_logger().info(
                    '尚未确认目标地图的有效实时定位；将继续等待官方定位。'
                    '若官方尚未定位，请用 RViz 2D Pose Estimate 设置当前位置和朝向。')

    def status(self, phase, error=''):
        self.status_message = String(data=json.dumps(dict(phase=phase, error=error,
            map_name=self.cfg['map_name'], map_id=(self.manifest or {}).get('map_id'),
            map_sha256=(self.manifest or {}).get('map_sha256'),
            scene_dir=str(self.scene)), ensure_ascii=False))
        self.status_pub.publish(self.status_message)

    def on_state(self, msg):
        self.state, self.state_at = msg, time.monotonic()

    def check(self):
        if self.stop.is_set() or not rclpy.ok():
            raise RuntimeError('Official SLAM operation canceled')

    def wait(self, predicate, timeout, error):
        end = time.monotonic()+timeout
        while not predicate():
            self.check()
            if time.monotonic() >= end:
                raise TimeoutError(error)
            time.sleep(.05)

    def query_map(self):
        self.wait(self.client.service_is_ready, 5, '官方地图服务不可用，请恢复厂家应用/Ready模式')
        error = None
        for _ in range(3):  # Read-only requests may be retried across boards.
            req = GetStoredMapByName.Request()
            req.map_name, req.header.stamp = self.cfg['map_name'], self.get_clock().now().to_msg()
            future = self.client.call_async(req)
            try:
                self.wait(future.done, 5, '官方地图查询超时')
                return future.result()
            except TimeoutError as exc:
                future.cancel()
                error = exc
        raise error

    def ready_command(self):
        self.wait(lambda: self.command.get_subscription_count() > 0 and self.state is not None
                  and time.monotonic()-self.state_at < 2.5,
                  self.cfg['startup_timeout'], '官方任务引擎不可用；请退出 Develop_Nav 并恢复厂家 SLAM/导航应用')

    def send_command(self, text):
        self.ready_command()
        self.command.publish(String(data=text))
        self.get_logger().info('官方 SLAM 指令：'+text)

    def start(self):
        self.start_timer.cancel()
        self.worker = threading.Thread(target=self.initialize, daemon=True)
        self.worker.start()

    def initialize(self):
        try:
            with self.operation:
                if self.cfg['mode'] == 'mapping':
                    self.ready_command()
                    if self.state.main_state != 0:
                        raise RuntimeError('官方任务引擎忙，不能开始新建图')
                    existing = self.query_map()
                    if existing.code == 0 and existing.map_id > 0:
                        raise RuntimeError('官方地图名称已存在，请更换 map_name 与 scene_dir')
                    self.send_command('start_mapping')
                    self.wait(lambda: self.state.slam_state == 2 and time.monotonic()-self.state_at < 2.5,
                              30, '未确认官方进入建图状态；不会重复发送 start_mapping')
                    self.mapping_started = True
                    self.status('mapping')
                    self.get_logger().info('建图中；走完后调用 /x2_official/save_map 保存并打开标点网页。Ctrl+C不会自动保存。')
                elif self.cfg['mode'] == 'save':
                    self.save_map()
                else:
                    reply = self.query_map()
                    self.load_map(reply)
                    self.localization_prompt_at = time.monotonic() + 5.0
                    self.get_logger().info('官方地图已显示，正在检查已有官方定位；定位有效时自动沿用，无需 RViz 重定位。')
        except Exception as exc:
            self.status('error', str(exc))
            self.get_logger().error(str(exc))

    def load_map(self, reply):
        if reply.code != 0 or reply.map_id <= 0:
            raise RuntimeError(f'找不到官方地图 {self.cfg["map_name"]}: code={reply.code}')
        manifest, config, pgm = export_map(self.cfg['map_root'], self.scene, reply.map_id, self.cfg['map_name'])
        self.manifest = manifest
        msg = OccupancyGrid()
        msg.header.frame_id, msg.header.stamp = 'map', self.get_clock().now().to_msg()
        msg.info.resolution = config['resolution']
        msg.info.width, msg.info.height = manifest['width'], manifest['height']
        msg.info.origin.position.x, msg.info.origin.position.y = config['origin'][:2]
        msg.info.origin.orientation.w = 1.0
        data = np.full(pgm.shape, -1, dtype=np.int8)
        data[pgm == 254], data[pgm == 0] = 0, 100
        msg.data = np.flipud(data).reshape(-1).tolist()
        self.map_pub.publish(msg)
        if self.cfg['start_editor'] and self.editor is None:
            self.editor = subprocess.Popen(['/usr/bin/python3','-m','x2_fetch.official_editor',
                '--map-yaml',str(self.scene/'map.yaml'),'--route-file',str(self.scene/'points.yaml'),
                '--port',str(self.cfg['editor_port']),'--no-browser'])
        self.status('map_loaded')
        self.get_logger().info(f'官方地图 ID={reply.map_id} 已导出：{self.scene}')

    def save_map(self):
        self.ready_command()
        if not self.save_sent:
            if self.state.slam_state != 2:
                raise RuntimeError('官方当前不在建图状态，未发送保存命令')
            existing = self.query_map()
            if existing.code == 0 and existing.map_id > 0:
                raise RuntimeError('同名地图已存在，拒绝覆盖')
            self.send_command('stop_mapping:'+self.cfg['map_name'])
            self.save_sent = True
        self.status('saving')
        deadline = time.monotonic()+self.cfg['save_timeout']
        while time.monotonic() < deadline:
            self.check()
            reply = self.query_map()
            if reply.code == 0 and reply.map_id > 0:
                self.load_map(reply)
                return
            self.stop.wait(1)
        raise TimeoutError('官方地图保存尚未确认；可再次调用save_map查询，不会重发保存命令')

    def on_save(self, req, res):
        if self.cfg['mode'] not in ('mapping','save'):
            res.success, res.message = False, '此入口不是建图/保存模式'
            return res
        if not self.operation.acquire(blocking=False):
            res.success, res.message = False, 'SLAM 操作正在进行'
            return res
        try:
            self.save_map()
            res.success, res.message = True, f'已保存并导出到 {self.scene}'
        except Exception as exc:
            res.success, res.message = False, str(exc)
            self.status('error', str(exc))
        finally:
            self.operation.release()
        return res

    def on_initial_pose(self, msg):
        if self.manifest is None or self.cfg['mode'] not in ('localization','export'):
            return
        if msg.header.frame_id != 'map' or not self.operation.acquire(blocking=False):
            return
        def relocate():
            try:
                self.ready_command()
                if self.state.main_state not in (0,1):
                    raise RuntimeError('官方任务运行中，不能重定位')
                pose = copy.deepcopy(msg.pose.pose)
                q = pose.orientation
                if not all(math.isfinite(v) for v in (q.x,q.y,q.z,q.w)) or not .99 <= q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w <= 1.01:
                    raise ValueError('Invalid initial orientation')
                u,v = world_to_pixel(self.manifest, pose.position.x, pose.position.y)
                if not (0 <= u < self.manifest['width'] and 0 <= v < self.manifest['height']):
                    raise ValueError('初始位姿在官方地图范围外')
                pose.position.x, pose.position.y, pose.position.z = u,v,0.0
                self.status('relocalizing')
                self.send_command('start_relocalization:'+str(self.manifest['map_id']))
                if self.stop.wait(1.0):
                    return
                self.wait(lambda: self.pose_pub.get_subscription_count() > 0, 10, '官方初始位姿接收端不可用')
                self.pose_pub.publish(pose)
                self.status('relocalizing')
                self.get_logger().info(f'初始位姿已转换为官方像素 ({u:.2f},{v:.2f}) 并发送；等待定位状态和新鲜里程计')
            except Exception as exc:
                self.status('error', str(exc))
                self.get_logger().error(str(exc))
            finally:
                self.operation.release()
        self.worker = threading.Thread(target=relocate, daemon=True)
        self.worker.start()

    def on_odom(self, msg):
        if self.manifest is None or self.state is None or self.state.slam_state != 3 or self.state.loc_map_id != self.manifest['map_id']:
            return
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        if (msg.header.frame_id != 'map' or time.monotonic()-self.state_at > 2.5
                or not 0 <= self.get_clock().now().nanoseconds/1e9-stamp <= .5):
            return
        tf = TransformStamped()
        tf.header = msg.header
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w)) or not .99 <= q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w <= 1.01:
            return
        tf.transform.translation.x,tf.transform.translation.y,tf.transform.translation.z = p.x,p.y,p.z
        tf.transform.rotation = msg.pose.pose.orientation
        self.marker_pub.publish(make_markers(tf, [[.15,.25],[.15,-.25],[-.15,-.25],[-.15,.25]], self.get_clock().now().to_msg()))
        current = json.loads(self.status_message.data)['phase']
        if current in ('map_loaded', 'relocalizing') and not self.operation.locked():
            self.status('localized')
            self.localization_prompt_at = None
            if current == 'map_loaded':
                self.get_logger().info(
                    f'已沿用官方地图 {self.cfg["map_name"]} 的有效实时定位，无需 RViz 重定位。')
            else:
                self.get_logger().info('官方重定位已确认，已收到目标地图的有效实时位姿。')

    def close(self):
        self.stop.set()
        if self.worker:
            self.worker.join(timeout=2)
        if self.editor and self.editor.poll() is None:
            self.editor.send_signal(signal.SIGINT)
            try:
                self.editor.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.editor.terminate()


def main():
    import fcntl
    import os
    # Only the local adapter is locked. No vendor process is stopped or restarted.
    lock = open(f'/tmp/x2_official_slam_{os.getuid()}_{os.environ.get("ROS_DOMAIN_ID","0")}.lock','a')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():
            continue
        try:
            command = (proc/'cmdline').read_bytes().split(b'\0')
        except OSError:
            continue
        if any(Path(c.decode(errors='replace')).name in ('spark_lio_mapping','ndt_lio_relocalizer','cmd_to_aimavel') for c in command[:2]):
            raise RuntimeError('请先正常停止自研 FAST-LIO/Nav2/速度桥入口，再启动官方入口')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = OfficialSlam()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        executor.shutdown(timeout_sec=5)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        lock.close()
