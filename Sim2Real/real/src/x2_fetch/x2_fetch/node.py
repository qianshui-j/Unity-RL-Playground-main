"""Own the fetch task; proxy web goals only while standing at the kitchen."""
from __future__ import annotations
import json
import math
import signal
import threading
import time
import uuid
from pathlib import Path
from yaml import YAMLError

import rclpy
from rclpy.action import ActionClient, ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.time import Time
from action_msgs.msg import GoalStatus
from std_msgs.msg import String, Bool, Header
from geometry_msgs.msg import Vector3Stamped
from std_srvs.srv import Trigger
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener
from aimdk_msgs.srv import GetMcAction, SetMcAction, GetAllJointState, PlayTts
from x2_grasp.action import Grasp, ExecuteCommand
from x2_grasp.msg import PerceptionStatus
from x2_arm.hardware_node import joint_states_to_arm_pos
from .workflow import Pose, resolve_fetch_destination, run_task, run_navigation, target_is_grasp_ready


class FetchNode(Node):
    def __init__(self):
        super().__init__("x2_fetch")
        defaults = dict(execute=False, points_file="", kitchen="kitchen", frame_id="map",
                        base_frame="base_link", text_topic="/x2_fetch/asr_text",
                        destination_keywords=["厨房"], verb_keywords=["拿", "取", "带"],
                        object_keywords=["水"], target="bottle", navigation_timeout=180.0,
                        target_vector_topic="/x2_rgbd_localizer/target_vector",
                        grasp_ready_timeout=8.0,
                        confirm_stopped=True, visual_approach=False,
                        approach_entry_distance=1.0, approach_step_limit=.25,
                        approach_distance_limit=.8, approach_timeout=45.0,
                        approach_max_steps=4, approach_max_speed=.35,
                        approach_profile='', approach_grasp_config='', approach_grasp_margin=.05,
                        approach_backend='calibrated_mc', approach_mc_speed=.30,
                        approach_mc_lateral_speed=.35,
                        post_grasp_retreat_distance=.50, post_grasp_retreat_speed=.30,
                        approach_body_front=.15, approach_target_clearance=.20,
                        search_before_selection=False, search_scan_timeout=30.0, search_timeout=120.0,
                        search_frame_wait_timeout=5.0, search_frame_retries=3,
                        grasp_target_x_min=0.24, grasp_target_x_max=0.48,
                        grasp_target_y_min=-0.60, grasp_target_y_max=-0.10,
                        handover_enabled=True,
                        handover_target_xyz=[0.35, -0.20, 0.30],
                        handover_target_rpy=[-1.5708, 0.0, -1.5708],
                        handover_fixed_right_arm=[-0.49367111, 0.056, 0.00311291,
                                                  -1.47892964, -1.70824913, -0.08954677,
                                                  -0.39089290],
                        handover_preserve_orientation=False,
                        handover_pre_distance=0.10, handover_pre_lift=0.05,
                        handover_orientation_weight=0.5,
                        handover_orientation_eps=0.05,
                        handover_position_tolerance=0.01,
                        handover_ik_backend="auto",
                        handover_extend_duration=3.5,
                        handover_release_duration=1.0,
                        handover_retract_duration=3.0,
                        handover_settle=0.5, handover_dwell=1.0,
                        handover_right_hold_position=0.10,
                        handover_left_position=1.0,
                        selection_timeout=600.0, grasp_timeout=240.0,
                        navigation_behavior_tree="", navigate_action="/navigate_to_pose",
                        navigate_action_type="nav2_msgs/action/NavigateToPose", action_server_timeout=15.0,
                        require_navigation_ready=True, listen_requires_localization=True,
                        startup_greeting=False, startup_destination="", greeting_requires_localization=False,
                        greeting_wait_for_asr=False, greeting_raw_topic="",
                        bridge_required=True, announce=True, task_mode="fetch",
                        navigation_backend="nav2", official_map_id=0, official_manifest="",
                        official_max_speed=0.2, official_target_radius=0.25,
                        official_use_point_navigation=True,
                        official_return_max_speed=0.2, official_return_target_radius=0.25)
        backend = self.declare_parameter("navigation_backend", defaults["navigation_backend"]).value
        legacy_only = {"navigate_action", "navigate_action_type", "navigation_behavior_tree", "base_frame"}
        for k, v in defaults.items():
            if k != "navigation_backend" and not (backend == "official" and k in legacy_only):
                self.declare_parameter(k, v)
        self.cfg = {k: self.get_parameter(k).value if self.has_parameter(k) else v for k,v in defaults.items()}
        self.official = self.cfg["navigation_backend"] == "official"
        if self.cfg["navigation_backend"] not in ("nav2", "official"):
            raise ValueError("navigation_backend must be nav2 or official")
        if self.official:
            from .official_map import load_binding
            manifest = load_binding(self.cfg["official_manifest"], self.cfg["points_file"])
            if manifest['map_id'] != self.cfg['official_map_id']:
                raise ValueError("Official map ID does not match points manifest")
            self.cfg['bridge_required'] = False
        for key in ("navigation_timeout", "selection_timeout", "grasp_timeout", "action_server_timeout"):
            if not math.isfinite(self.cfg[key]) or self.cfg[key] <= 0:
                raise ValueError(f"{key} must be positive and finite")
        for key in ('approach_entry_distance', 'approach_step_limit', 'approach_distance_limit',
                    'approach_timeout', 'approach_max_speed'):
            if not math.isfinite(self.cfg[key]) or self.cfg[key] <= 0:
                raise ValueError(f'{key} must be positive and finite')
        if not 1 <= self.cfg['approach_max_steps'] <= 10:
            raise ValueError('approach_max_steps must be in [1,10]')
        if self.cfg['approach_max_speed'] > .8 or self.cfg['approach_step_limit'] > self.cfg['approach_distance_limit']:
            raise ValueError('微调速度不能超过0.8m/s，单步上限不能超过总位移上限')
        if self.cfg['visual_approach'] and not self.official:
            raise ValueError('visual_approach requires official navigation')
        if self.cfg['approach_backend'] not in ('calibrated_mc', 'rgbd_odom_mc'):
            raise ValueError('approach_backend must be calibrated_mc or rgbd_odom_mc')
        if self.cfg['approach_backend'] == 'rgbd_odom_mc':
            from .rgbd_odom_policy import RGBDOdomPolicy
            RGBDOdomPolicy(self.cfg)  # Validate limits even before the first task.
            front, gap = self.cfg['approach_body_front'], self.cfg['approach_target_clearance']
            if (not all(math.isfinite(v) for v in (front,gap)) or front < 0 or gap <= 0
                    or not self.cfg['grasp_target_x_min'] <= front+gap <= self.cfg['grasp_target_x_max']):
                raise ValueError('身体前缘偏移＋目标间距必须位于抓取前向范围内')
        if self.cfg['search_before_selection'] and not (self.official and self.cfg['visual_approach']):
            raise ValueError('选瓶前搜索需要官方导航和视觉微调')
        for key in ('search_scan_timeout','search_timeout','search_frame_wait_timeout'):
            if not math.isfinite(self.cfg[key]) or self.cfg[key]<=0:
                raise ValueError(key+' must be finite and positive')
        if not 1 <= self.cfg['search_frame_retries'] <= 5:
            raise ValueError('search_frame_retries must be in [1,5]')
        if not Path(self.cfg["points_file"]).expanduser().is_file():
            raise ValueError("points_file 不存在，请指定地图编辑器保存的 YAML")
        if self.cfg["task_mode"] not in ("fetch", "navigation_only"):
            raise ValueError("task_mode 必须为 fetch 或 navigation_only")
        self.destination_name = ""
        self.destination_key = ""
        self.destination_navigation = {}
        self.target_vector = None
        self.target_vector_at = 0.0
        self.target_vector_seq = 0
        self.selection = {}
        self.selection_history = {}
        self.selection_snapshot = None
        self.selection_after_ns = 0
        self.selected_id = ''
        self.forced_ready_stamp = 0
        self.vector_history = {}
        self.depth_status_history = {}
        self.approach_controller = None
        self.approach_preview = None
        self.approach_progress = {}
        self.search_session = ''
        self.search_result = None
        self.reacquire_id = ''
        self.reacquire_result = None
        self.search_request_id = ''
        self.search_frames = {}
        self.search_travelled = 0.
        self.group = ReentrantCallbackGroup()
        self.lock = threading.RLock()
        self.phase, self.error = ("greeting" if self.cfg["startup_greeting"] and not self.cfg["startup_destination"] else "idle"), ""
        self.stop = threading.Event()
        self.worker = None
        self.web_handle = None
        self.web_done = threading.Event()
        self.web_result = None
        self.backend_handle = None
        self.command_handle = None
        self.held_home = None
        self.ready = self.localized = self.allowed = self.registered = False
        self.allowed_at = self.odom_at = 0.0
        self.odom = None
        self.odom_seq = 0
        self.tf = None if self.official else Buffer()
        self.listener = None if self.official else TransformListener(self.tf, self)
        client_kw = {"callback_group": self.group}
        prefix = "/aimdk_5Fmsgs/srv/"
        self.get_mode = self.create_client(GetMcAction, prefix + "GetMcAction", **client_kw)
        self.set_mode = self.create_client(SetMcAction, prefix + "SetMcAction", **client_kw)
        self.joints = self.create_client(GetAllJointState, prefix + "GetAllJointState", **client_kw)
        self.tts = self.create_client(PlayTts, prefix + "PlayTts", **client_kw)
        self.lock_selection = self.create_client(Trigger, '/x2_fetch/lock_selection', **client_kw)
        self.reacquire_pub = self.create_publisher(String,'/x2_fetch/reacquire_request',10)
        self.create_subscription(String,'/x2_fetch/reacquire_result',self.on_reacquire_result,10)
        self.search_pub = self.create_publisher(String,'/x2_fetch/search_request',10)
        self.create_subscription(String,'/x2_fetch/search_result',self.on_search_result,10)
        for key,topic in (('rgb','/x2_fetch/search_frame'),('depth','/x2_rgbd_localizer/frame_ready')):
            self.create_subscription(Header,topic,lambda msg,k=key:self.on_search_frame(k,msg),
                QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.backend = ActionClient(self, Grasp, "/x2_fetch/backend_grasp", **client_kw)
        self.commands = ActionClient(self, ExecuteCommand, "/x2_grasp/execute_command", **client_kw)
        if self.official:
            from .official_navigation import OfficialNavigation
            self.navigator = OfficialNavigation(self)
        else:
            from agibot_tour.navigation_adapter import NavigationAdapter
            self.navigator = NavigationAdapter(self, action_name=self.cfg["navigate_action"],
                                               action_type=self.cfg["navigate_action_type"],
                                               behavior_tree=self.cfg["navigation_behavior_tree"],
                                               server_timeout=self.cfg["action_server_timeout"])
        transient = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sensor = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.status_pub = self.create_publisher(String, "/x2_fetch/status", transient)
        self.vision_pub = self.create_publisher(Bool, "/x2_fetch/vision_enabled", transient)
        self.permit_pub = None if self.official else self.create_publisher(Bool, "/x2_fetch/motion_allowed", 1)
        if not self.cfg["startup_destination"]:
            self.create_subscription(String, self.cfg["text_topic"], self.on_text, 10)
        self.create_subscription(Vector3Stamped, self.cfg["target_vector_topic"],
                                 self.on_target_vector, sensor)
        self.create_subscription(String, '/x2_fetch/selection', self.on_selection, 10)
        self.create_subscription(Header, '/x2_grasp/forced_bbox_ready', self.on_forced_ready, 10)
        self.create_subscription(PerceptionStatus, '/x2_rgbd_localizer/status', self.on_depth_status, 10)
        if not self.official:
            self.create_subscription(Bool, "/navigation/ready", self.on_ready, transient)
            self.create_subscription(Bool, "/localization/map_odom_locked", self.on_localized, transient)
            self.create_subscription(Bool, "/navigation/motion_allowed", self.on_allowed, 10)
            self.create_subscription(Bool, "/cmd_vel_to_aima_velocity/registered", self.on_registered, transient)
            self.create_subscription(Odometry, "/odom", self.on_odom, sensor)
        self.create_service(Trigger, "/x2_fetch/cancel", self.on_cancel, callback_group=self.group)
        self.server = ActionServer(self, Grasp, "/x2_fetch/web_grasp",
                                   execute_callback=self.web_execute,
                                   goal_callback=self.web_goal, cancel_callback=self.web_cancel,
                                   callback_group=self.group)
        self.create_timer(0.05, self.heartbeat, callback_group=self.group)
        self.create_timer(1.0, self.publish_status)
        self.publish_status()
        self.greeting_timer = None
        self.startup_submitted = False
        self.startup_timer = None
        if self.cfg['startup_destination']:
            self.startup_timer = self.create_timer(.5, self.start_automatic_task)
            self.get_logger().info(f"自动任务：定位就绪后去{self.cfg['startup_destination']}拿水，不等待语音")
        elif self.cfg["startup_greeting"]:
            self.greeting_timer = self.create_timer(.5, self.start_greeting)
            self.get_logger().info("等待定位成功和语音组件就绪，问候后开始收音" if self.cfg["greeting_requires_localization"]
                                   else "等待语音组件就绪，问候后开始收音")
        else:
            self.get_logger().info("按地图地点名称匹配，回复后导航")

    def start_automatic_task(self):
        if self.startup_submitted or self.stop.is_set():
            self.startup_timer.cancel()
            return
        # Reuse the localization readiness previously used before the greeting.
        localized = self.navigator.localized(idle=True) if self.official else self.localized
        if self.cfg['listen_requires_localization'] and not localized:
            return
        if self.cfg['require_navigation_ready'] and not self.ready:
            return
        self.startup_submitted = True
        self.startup_timer.cancel()
        text = f"去{self.cfg['startup_destination']}拿水"
        self.get_logger().info('启动自动任务：'+text)
        if not self.submit_task(text):
            self.error = self.error or '自动任务未能匹配目的地点'
            self.stop.set()
            self.stage('failed')

    def start_greeting(self):
        if self.stop.is_set():
            self.greeting_timer.cancel()
            return
        if self.cfg["greeting_requires_localization"]:
            localized = self.navigator.localized(idle=True) if self.official else self.localized
            if not localized:
                return
            # In Nav2 execution, greet only when the same runtime that enables
            # listening is ready; otherwise the invitation would precede audio.
            if not self.official and self.cfg["require_navigation_ready"] and not self.ready:
                return
        if self.cfg["greeting_wait_for_asr"]:
            if not self.count_publishers(self.cfg["text_topic"]):
                return
            raw = self.cfg["greeting_raw_topic"]
            if raw and not self.count_publishers(raw):
                return
        self.greeting_timer.cancel()
        self.worker = threading.Thread(target=self.greet, name="fetch-greeting", daemon=True)
        self.worker.start()

    def greet(self):
        text = "你好，有什么需要帮忙的吗？"
        response = None
        try:
            if self.cfg["announce"]:
                request = PlayTts.Request()
                request.tts_req.text = text
                request.tts_req.domain = "x2_fetch"
                request.tts_req.trace_id = f"x2_fetch_greeting_{time.time_ns()}"
                request.tts_req.priority_level.value = 4
                self.get_logger().info("机器人回复：" + text)
                # Greeting is an interaction, also enabled in motion preview.
                response = self.call(self.tts, request)
                error = self.tts_error(response)
                if error:
                    raise RuntimeError(error)
        except Exception as exc:
            self.error = "启动问候播报失败：" + str(exc)
            self.get_logger().warning(self.error)
        finally:
            if self.cfg["announce"]:
                # SDK provides an estimate, not a trace-specific playback-ended event.
                duration = response.tts_resp.estimated_duration / 1000.0 if response else 0.0
                self.stop.wait(min(30.0, max(duration, len(text)/3.0) + .8))
            if not self.stop.is_set():
                self.stage("idle")
                self.get_logger().info("已开始收音，请说出需要前往的地点和任务")

    def on_ready(self, m):
        changed = self.ready != m.data
        self.ready = m.data
        if changed:
            self.publish_status()

    def on_localized(self, m):
        changed = self.localized != m.data
        self.localized = m.data
        if changed:
            self.publish_status()

    def on_allowed(self, m):
        self.allowed, self.allowed_at = m.data, time.monotonic()

    def on_registered(self, m):
        self.registered = m.data

    def on_odom(self, m):
        self.odom, self.odom_at = m, time.monotonic()
        self.odom_seq += 1

    def on_target_vector(self, message):
        values = (message.vector.x, message.vector.y, message.vector.z)
        if not all(math.isfinite(float(value)) for value in values):
            return
        self.target_vector = message
        self.target_vector_at = time.monotonic()
        self.target_vector_seq += 1
        stamp = self.stamp_ns(message.header)
        with self.lock:
            self.vector_history[stamp] = message
            while len(self.vector_history) > 20:
                self.vector_history.pop(next(iter(self.vector_history)))
            pinned = self.latch_selection_snapshot()
        if pinned:
            self.publish_status()

    @staticmethod
    def stamp_ns(header):
        return header.stamp.sec * 10**9 + header.stamp.nanosec

    def on_depth_status(self, message):
        if message.source != 'rgbd' or message.stage != 'depth_localization':
            return
        stamp = message.image_stamp.sec*10**9+message.image_stamp.nanosec
        with self.lock:
            self.depth_status_history[stamp] = message
            while len(self.depth_status_history) > 20:
                self.depth_status_history.pop(next(iter(self.depth_status_history)))

    def on_forced_ready(self, message):
        self.forced_ready_stamp = self.stamp_ns(message)

    def on_selection(self, message):
        try:
            data = json.loads(message.data)
            if not isinstance(data['id'], str) or not data['id'] or not isinstance(data['stamp_ns'], int):
                return
            with self.lock:
                if (self.phase == 'waiting_for_selection' and self.web_handle is None
                        and data['id'] != self.selection.get('id')):
                    # A new click cannot reuse a previous click's image/vector.
                    previous_stamp = self.selection.get('stamp_ns',0)
                    now = self.get_clock().now().nanoseconds
                    if 0 < previous_stamp <= now:
                        self.selection_after_ns = max(self.selection_after_ns,previous_stamp)
                    self.selection_snapshot = None
                self.selection = data
                self.selection_history[data['stamp_ns']] = data
                while len(self.selection_history) > 20:
                    self.selection_history.pop(next(iter(self.selection_history)))
                pinned = self.latch_selection_snapshot()
            if pinned:
                self.publish_status()
        except (ValueError, KeyError, TypeError):
            return

    def latch_selection_snapshot(self):
        """Called under lock from either half of a same-frame RGB-D pair."""
        if (not self.cfg['visual_approach'] or self.cfg['approach_backend'] != 'rgbd_odom_mc'
                or self.phase != 'waiting_for_selection' or self.web_handle is not None):
            return False
        sid = self.selection.get('id')
        if not sid or (self.selection_snapshot and self.selection_snapshot['id'] == sid):
            return False
        now = self.get_clock().now().nanoseconds
        for stamp in sorted(self.vector_history):
            data, msg = self.selection_history.get(stamp, {}), self.vector_history[stamp]
            if (self.selection_after_ns < stamp <= now and data.get('id') == sid
                    and data.get('valid') is True and msg.header.frame_id == self.cfg['base_frame']
                    and self.stamp_ns(msg.header) == stamp
                    and all(math.isfinite(v) for v in (msg.vector.x,msg.vector.y,msg.vector.z))):
                self.selection_snapshot = dict(id=sid,stamp_ns=stamp,message=msg)
                return True
        return False

    def selected_snapshot_observation(self):
        self.check()
        with self.lock:
            pinned = self.selection_snapshot
            if pinned is None or pinned['id'] != self.selected_id:
                raise RuntimeError('TARGET_SNAPSHOT: 本次选择尚无已确认的同帧RGB-D快照')
            return pinned['message']

    def heartbeat(self):
        if self.official:
            return
        allowed = (self.cfg["execute"] and not self.stop.is_set()
                   and self.phase in ("outbound", "returning") and self.ready
                   and self.allowed and time.monotonic() - self.allowed_at < 0.25)
        if rclpy.ok():
            self.permit_pub.publish(Bool(data=bool(allowed)))

    def publish_status(self):
        with self.lock:
            localized = self.ready if self.cfg["require_navigation_ready"] else self.localized
            data = dict(stage=self.phase, error=self.error, execute=self.cfg["execute"],
                        vision_enabled=self.cfg["task_mode"] == "fetch" and not self.stop.is_set()
                        and self.phase in ("settling", "visual_search", "search_approach", "waiting_for_selection", "approach_assessment", "visual_align",
                                           "final_target_lock", "grasp_ready", "grasping", "holding_return"),
                        audio_enabled=bool(not self.cfg["startup_destination"] and (localized or not self.cfg["listen_requires_localization"]) and not self.stop.is_set()
                                           and self.phase in ("idle", "completed")),
                        navigation_ready=self.ready, localization_locked=self.localized,
                        web_grasp_enabled=self.cfg["task_mode"] == "fetch" and self.phase == "waiting_for_selection" and self.web_handle is None,
                        kitchen=self.destination_name or self.cfg["kitchen"], arm="right",
                        destination=self.destination_name, destination_id=self.destination_key,
                        startup_destination=self.cfg["startup_destination"],
                        task_mode=self.cfg["task_mode"], selection_id=self.selection.get('id', ''),
                        visual_approach=self.cfg['visual_approach'],
                        approach_backend=self.cfg['approach_backend'],
                        selection_snapshot=({k:self.selection_snapshot[k] for k in ('id','stamp_ns')}
                            if self.selection_snapshot else None),
                        camera_update_timeout=self.cfg['search_frame_wait_timeout'],
                        approach_snapshot=(getattr(self.approach_controller,'fixed_target',None) is not None
                            and self.phase in ('approach_assessment','visual_align','grasp_ready','final_target_lock')),
                        search_session=self.search_session,
                        approach_progress=self.approach_progress)
        self.status_pub.publish(String(data=json.dumps(data, ensure_ascii=False)))
        self.vision_pub.publish(Bool(data=data['vision_enabled']))

    def stage(self, value):
        if (value == 'waiting_for_selection' and self.cfg['visual_approach']
                and self.cfg['approach_backend'] == 'rgbd_odom_mc'):
            # Subscribe before the click/first selected image, so capture-time
            # odometry exists when the RGB-D pair arrives. No MC source is registered.
            self.get_approach_controller()
        with self.lock:
            if (value == 'waiting_for_selection' and self.cfg['visual_approach']
                    and self.cfg['approach_backend'] == 'rgbd_odom_mc'):
                self.selection_snapshot = None
                self.selection_after_ns = self.get_clock().now().nanoseconds
                self.selection = {}
                self.selection_history.clear()
                self.selected_id = ''
            self.phase = value
        self.heartbeat()
        self.publish_status()
        self.get_logger().info(f"取水阶段：{value}")

    def check(self):
        if self.stop.is_set() or not rclpy.ok():
            raise RuntimeError("取水任务已取消")
        if getattr(self,'approach_controller',None) is not None and self.approach_controller.cleanup_error:
            raise RuntimeError(self.approach_controller.cleanup_error)

    def wait(self, future, timeout):
        deadline = time.monotonic() + timeout
        while not future.done():
            self.check()
            if time.monotonic() > deadline:
                raise TimeoutError("等待 ROS 响应超时")
            time.sleep(0.03)
        return future.result()

    def call(self, client, request):
        self.check()
        if not client.wait_for_service(timeout_sec=2.0):
            raise RuntimeError(f"服务不可用：{client.srv_name}")
        return self.wait(client.call_async(request), 5.0)

    def on_text(self, msg):
        if not self.cfg['startup_destination']:
            self.submit_task(msg.data)

    def submit_task(self, text):
        with self.lock:
            if self.phase not in ("idle", "completed") or (self.worker and self.worker.is_alive()):
                return
        try:
            if self.official:
                from .official_map import load_binding
                manifest = load_binding(self.cfg['official_manifest'], self.cfg['points_file'])
                if manifest['map_id'] != self.cfg['official_map_id']:
                    raise ValueError('官方点位地图 ID 已变更，请重新启动对应地图入口')
            destination = resolve_fetch_destination(text, self.cfg["points_file"], self.cfg["frame_id"],
                                                    self.cfg["verb_keywords"], self.cfg["object_keywords"])
        except (ValueError, OSError, YAMLError) as exc:
            self.error = str(exc)
            self.publish_status()
            self.get_logger().warning(f"未接单：{exc}")
            return
        if destination is None:
            return
        with self.lock:
            if self.phase not in ("idle", "completed") or (self.worker and self.worker.is_alive()):
                return
            if self.cfg["startup_destination"] and self.stop.is_set():
                return
            self.phase, self.error = "accepting", ""
            self.destination_name, self.destination_key = destination.name, destination.key
            self.destination_navigation = destination.navigation
            if not self.cfg["startup_destination"]:
                self.stop.clear()
            # Disable raw/ASR listening before TTS to avoid recognizing our own reply.
            self.publish_status()
            self.worker = threading.Thread(target=self.run, args=(destination.pose,), name="fetch-task", daemon=True)
            self.worker.start()
            return True

    def run(self, destination):
        try:
            self.search_travelled = 0.
            if self.cfg["execute"] and self.cfg["require_navigation_ready"] and not self.ready:
                if self.cfg["listen_requires_localization"]:
                    raise RuntimeError("导航尚未就绪，请先完成新地图定位")
                self.stage("waiting_for_navigation")
                self.get_logger().info("已收到任务，等待定位和导航就绪后执行")
                deadline = time.monotonic() + self.cfg["navigation_timeout"]
                while not self.ready:
                    self.check()
                    if time.monotonic() >= deadline:
                        raise TimeoutError("已接收任务，但等待导航就绪超时")
                    self.stop.wait(.05)
                self.stage("accepting")
            if self.cfg["execute"] and self.cfg["bridge_required"] and not self.registered:
                raise RuntimeError("导航速度源尚未注册")
            if not self.cfg["startup_destination"]:
                self.say(f"好嘞，我这就去{self.destination_name}帮你拿", wait_for_result=True)
            if self.cfg["task_mode"] == "navigation_only":
                run_navigation(self, destination)
            else:
                run_task(self, destination)
        except Exception as exc:
            self.error = str(exc)
            self.stop.set()
            self.navigator.cancel_active()
            self.stage("failed")
            self.get_logger().error(self.error)
        finally:
            if self.web_handle is not None and not self.web_done.is_set():
                self.web_result = Grasp.Result(success=False, target=self.cfg["target"], error=self.error or "任务结束")
                self.web_done.set()
            self.heartbeat()

    def capture_home(self):
        if self.official:
            if not self.navigator.localized(idle=True):
                raise RuntimeError("无法从官方定位记录 A 点，请先完成当前官方地图重定位")
            home = self.navigator.pose
            self.get_logger().info(f"本次官方地图 A 点：{home}")
            return home
        deadline = time.monotonic() + 5.0
        while True:
            self.check()
            try:
                transform = self.tf.lookup_transform(self.cfg["frame_id"], self.cfg["base_frame"], Time())
                age = (self.get_clock().now() - Time.from_msg(transform.header.stamp)).nanoseconds / 1e9
                if not 0 <= age <= 0.5:
                    raise RuntimeError("map 到 base_link 的位姿过期")
                t, q = transform.transform.translation, transform.transform.rotation
                yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
                if not all(math.isfinite(v) for v in (t.x, t.y, yaw)):
                    raise RuntimeError("出发位姿无效")
                home = Pose(t.x, t.y, yaw)
                self.get_logger().info(f"本次 A 点：{home}")
                return home
            except Exception:
                if time.monotonic() > deadline:
                    raise RuntimeError("无法记录新鲜 A 点位姿，请先在当前地图完成定位")
                time.sleep(0.1)

    def navigate(self, pose):
        if not self.cfg["execute"]:
            self.get_logger().info(f"预览导航目标：{pose}；未发送导航 goal")
            return
        def control():
            if self.stop.is_set() or not rclpy.ok():
                return "canceled"
            if not self.official and self.cfg["require_navigation_ready"] and not self.ready:
                return "navigation_not_ready"
            return None
        if self.official:
            self.mode("STAND_DEFAULT")
        target = pose
        if not self.official:
            from agibot_tour.route_config import Waypoint
            target = Waypoint("fetch", "取水", pose.x, pose.y, pose.yaw)
        options = {}
        if self.official:
            from .navigation_parameters import navigation_for_leg
            options['navigation_options'] = navigation_for_leg(
                self.cfg, self.destination_navigation, returning=self.phase == 'returning')
        result = self.navigator.navigate(target,
                                         self.cfg["frame_id"], self.cfg["navigation_timeout"], control, **options)
        if not result.succeeded:
            from .visual_approach import may_approach
            current = self.navigator.pose if self.official else None
            distance = math.hypot(pose.x-current.x, pose.y-current.y) if current is not None else None
            if may_approach(result, enabled=self.cfg['visual_approach'],
                            outbound=self.phase == 'outbound' and self.cfg['task_mode'] == 'fetch',
                            distance=distance, limit=self.cfg['approach_entry_distance']):
                self.check()
                if self.cfg['approach_backend'] != 'rgbd_odom_mc' and not self.navigator.localized():
                    raise RuntimeError('受阻后定位无效，不能进入视觉接近')
                self.get_logger().warning(
                    f'桌前受阻 status={result.vendor_status} distance={distance:.3f}m，结束导航，转入选瓶和接近评估')
                return
            raise RuntimeError(result.message or result.status)

    def wait_stopped(self):
        if not self.cfg["execute"] or not self.cfg['confirm_stopped']:
            return
        if self.official:
            deadline = time.monotonic() + 10.0
            # Use pose deltas: the vendor Odometry twist may be unpopulated.
            self.navigator.stopped_samples = 0
            while time.monotonic() < deadline:
                self.check()
                if self.navigator.localized() and self.navigator.stopped_samples >= 5:
                    return
                time.sleep(.05)
            raise RuntimeError("官方定位未确认机器人停稳")
        deadline, samples, previous = time.monotonic() + 10.0, 0, -1
        while time.monotonic() < deadline:
            self.check()
            if time.monotonic() - self.odom_at >= 0.3:
                samples = 0
            if self.odom_seq != previous:
                previous = self.odom_seq
                twist = self.odom.twist.twist if self.odom else None
                good = (twist is not None and time.monotonic() - self.odom_at < 0.3
                        and all(math.isfinite(v) for v in (twist.linear.x, twist.linear.y, twist.angular.z))
                        and math.hypot(twist.linear.x, twist.linear.y) < 0.03
                        and abs(twist.angular.z) < 0.05)
                samples = samples + 1 if good else 0
                if samples >= 5:
                    return
            time.sleep(0.05)
        raise RuntimeError("未确认底盘停止")

    def read_arm(self):
        response = self.call(self.joints, GetAllJointState.Request())
        if any(j.error_code or not math.isfinite(j.velocity) for j in response.arm_joints):
            raise RuntimeError("机械臂故障或遥测无效")
        self.arm_speed = max((abs(j.velocity) for j in response.arm_joints), default=float("inf"))
        return joint_states_to_arm_pos(response.arm_joints)

    def mode(self, desired):
        if not self.cfg["execute"]:
            self.get_logger().info(f"预览模式切换：{desired}")
            return
        if desired not in ('STAND_DEFAULT', 'UPPERBODY_REMOTE_SPLIT'):
            raise ValueError('不支持的模式交接：'+desired)
        allowed = {'STAND_DEFAULT', desired}
        if desired == 'STAND_DEFAULT':
            allowed.update(('LOCOMOTION_DEFAULT', 'UPPERBODY_REMOTE_SPLIT'))
        deadline = time.monotonic()+15.
        attempts, next_request, previous = 0, 0., None
        last_reply = '尚未发送请求'
        current = '尚未获取'
        while time.monotonic() < deadline:
            self.check()
            self.read_arm()
            response = self.call(self.get_mode, GetMcAction.Request())
            self.check()
            info = response.info
            state = (response.header.code, info.action_desc, info.status.value)
            current = f'{info.action_desc}/{info.status.value} code={response.header.code}'
            if state != previous:
                self.get_logger().info(f'MC模式反馈：target={desired} current={current}')
                previous = state
            if response.header.code != 0:
                raise RuntimeError(f'GetMcAction查询失败：target={desired} current={current}')
            if info.action_desc not in allowed or info.status.value not in (100, 200):
                raise RuntimeError(f'MODE_CHANGED: 模式交接遇到异常状态 target={desired} current={current}')
            if info.action_desc == desired and info.status.value == 100:
                self.get_logger().info(f'MC模式已确认：{desired}/RUNNING requests={attempts}')
                return
            # Do not interrupt an in-progress transition. Retry only from a
            # known RUNNING source mode, never after an unknown RPC outcome.
            if info.status.value == 100 and attempts < 3 and time.monotonic() >= next_request:
                request = SetMcAction.Request()
                request.header.stamp = self.get_clock().now().to_msg()
                request.source = 'x2_arm'
                request.command.action_desc = desired
                attempts += 1
                self.get_logger().info(f'MC模式请求：target={desired} attempt={attempts}/3 current={current}')
                result = self.call(self.set_mode, request).response
                last_reply = (f'code={result.header.code} status={result.status.value} '
                              f'message={getattr(result, "message", "")}')
                self.get_logger().info(f'MC模式请求返回：target={desired} attempt={attempts}/3 {last_reply}')
                accepted = result.header.code == 0 and result.status.value == 1
                # Vendor-documented motion/preparation busy results only.
                busy = result.header.code in (8, 9, 100, 101, 102)
                if not accepted and not busy:
                    raise RuntimeError(f'模式 {desired} 被拒绝：{last_reply} current={current}')
                next_request = time.monotonic()+2.
            self.stop.wait(.2)
        self.check()
        raise RuntimeError(f'未确认模式 {desired}/RUNNING；current={current} '
                           f'attempts={attempts}/3 last_reply=({last_reply})')

    def web_goal(self, request):
        with self.lock:
            if self.phase != "waiting_for_selection" or self.web_handle is not None or self.stop.is_set():
                return GoalResponse.REJECT
            if request.target != self.cfg["target"]:
                return GoalResponse.REJECT
            if self.cfg['visual_approach']:
                if self.cfg['approach_backend'] == 'rgbd_odom_mc':
                    pinned = self.selection_snapshot
                    if pinned is None or pinned['id'] != self.selection.get('id'):
                        return GoalResponse.REJECT
                    self.selected_id = pinned['id']
                else:
                    age = (self.get_clock().now().nanoseconds-self.selection.get('stamp_ns', 0))/1e9
                    if not self.selection.get('valid') or not 0 <= age <= 1.0:
                        return GoalResponse.REJECT
                    self.selected_id = self.selection['id']
            self.web_done.clear()
            self.web_handle = "reserved"
        return GoalResponse.ACCEPT

    def web_cancel(self, handle):
        self.stop.set()
        return CancelResponse.ACCEPT

    def web_execute(self, handle):
        with self.lock:
            self.web_handle = handle
        while not self.web_done.wait(0.1):
            if handle.is_cancel_requested or not rclpy.ok():
                self.stop.set()
        result = self.web_result
        if handle.is_cancel_requested:
            handle.canceled()
        elif result.success:
            handle.succeed()
        else:
            handle.abort()
        with self.lock:
            self.web_handle = None
        return result

    def action(self, client, goal, timeout, slot, feedback=None):
        if not client.wait_for_server(timeout_sec=3.0):
            raise RuntimeError("Action 服务不可用")
        sending = client.send_goal_async(goal, feedback_callback=feedback)
        try:
            handle = self.wait(sending, 10.0)
        except Exception:
            # A delayed acceptance must be canceled, never left orphaned.
            def cancel_late(f):
                try:
                    h = f.result()
                    if h and h.accepted:
                        h.cancel_goal_async()
                except Exception:
                    pass
            sending.add_done_callback(cancel_late)
            raise
        if not handle or not handle.accepted:
            raise RuntimeError("Action 目标被拒绝")
        setattr(self, slot, handle)
        try:
            wrapped = self.wait(handle.get_result_async(), timeout)
            if wrapped.status != GoalStatus.STATUS_SUCCEEDED or not wrapped.result.success:
                raise RuntimeError(wrapped.result.error or f"Action status={wrapped.status}")
            return wrapped.result
        except Exception:
            handle.cancel_goal_async()
            raise
        finally:
            setattr(self, slot, None)

    def wait_web_grasp(self):
        selection_start_seq = self.target_vector_seq
        deadline = time.monotonic() + self.cfg["selection_timeout"]
        while True:
            self.check()
            handle = self.web_handle
            if handle is not None and not isinstance(handle, str):
                break
            if time.monotonic() > deadline:
                raise RuntimeError("等待网页选择超时")
            time.sleep(0.05)
        if self.cfg['visual_approach']:
            self.approach_selected_bottle()
        else:
            self.wait_for_grasp_ready(selection_start_seq)
        announced = False
        while True:
            if self.cfg['visual_approach']:
                self.get_logger().info('底盘接近已结束并释放，先确认站立模式')
                self.mode('STAND_DEFAULT')
                self.get_logger().info('站立模式已确认，等待0.5秒后切换上半身控制模式')
                self.stop.wait(.5)
                self.check()
            self.stage('grasp_ready')
            if not announced:
                self.say('我到了，正在帮你拿物品。', wait_for_result=True)
                announced = True
            self.mode('UPPERBODY_REMOTE_SPLIT')
            self.held_home = self.read_arm()
            # Reuse the existing stopped-camera check, including after correction.
            correction = self.finalize_selection() if self.cfg['visual_approach'] else None
            if correction is None:
                break
            self.mode('STAND_DEFAULT')
            self.approach_fixed_clearance(correction)
        self.stage("grasping")
        try:
            result = self.action(self.backend, Grasp.Goal(target=handle.request.target),
                                 self.cfg["grasp_timeout"], "backend_handle",
                                 lambda m: handle.publish_feedback(m.feedback))
            # The workflow verifies the holding return once before navigation.
            self.web_result = result
        except Exception as exc:
            self.web_result = Grasp.Result(success=False, target=handle.request.target, error=str(exc))
            raise
        finally:
            self.web_done.set()

    def selected_observation(self, after=0, *, max_age=.8):
        self.check()
        with self.lock:
            current = self.selection
            if current.get('id') != self.selected_id or not current.get('valid'):
                raise RuntimeError(current.get('error') or '所选水瓶已失锁')
            now = self.get_clock().now().nanoseconds
            if (current['stamp_ns']<=0 or current['stamp_ns']>now or
                    (max_age is not None and (now-current['stamp_ns'])/1e9>1.0)):
                raise RuntimeError('水瓶跟踪图像过期')
            for stamp in sorted(self.vector_history, reverse=True):
                data = self.selection_history.get(stamp, {})
                if (stamp > after and data.get('id') == self.selected_id and data.get('valid')
                        and stamp<=now and (max_age is None or (now-stamp)/1e9<=max_age)):
                    msg = self.vector_history[stamp]
                    if msg.header.frame_id == self.cfg['base_frame']:
                        return msg
        return None

    def fresh_selected_observation(self, after, deadline=float('inf')):
        deadline = min(deadline, time.monotonic()+self.cfg['grasp_ready_timeout'])
        while time.monotonic() < deadline:
            msg = self.selected_observation(after)
            if msg is not None:
                return msg
            time.sleep(.03)
        raise RuntimeError('等待所选水瓶的新鲜三维位置超时')

    def wait_official_idle(self, deadline=float('inf')):
        # Protocol ownership acknowledgement only; no stationary sample/velocity gate.
        deadline = min(deadline, time.monotonic()+5.)
        while time.monotonic() < deadline:
            self.check()
            if (self.navigator.state_at > self.navigator.released_at
                    and self.navigator.localized(idle=True)):
                return
            time.sleep(.03)
        raise RuntimeError('官方任务尚未释放控制权或定位无效')

    def approach_handoff(self, deadline):
        if self.cfg['approach_backend'] != 'rgbd_odom_mc':
            return self.wait_official_idle(deadline)
        self.check()
        # Local lifecycle only: never start MC while OUR outbound request is
        # still running. Do not wait for global SLAM/task-state heartbeats.
        if self.navigator.active is not None:
            raise RuntimeError('MC_HANDOFF_PENDING: 本取水任务的去程导航请求尚未结束')

    def on_search_frame(self,key,msg):
        stamp=self.stamp_ns(msg)
        with self.lock:
            if stamp>self.search_frames.get(key,(0,0.))[0]:
                self.search_frames[key]=(stamp,time.monotonic())

    def on_search_result(self,msg):
        try:
            data=json.loads(msg.data)
            with self.lock:
                if data.get('session')==self.search_session and data.get('id')==self.search_request_id:
                    self.search_result=data
        except (ValueError,TypeError,AttributeError):
            return

    def require_search_camera(self):
        self.check()
        now=self.get_clock().now().nanoseconds
        with self.lock:
            for key in ('rgb','depth'):
                stamp,received=self.search_frames.get(key,(0,0.))
                age,receipt_age=(now-stamp)/1e9,time.monotonic()-received
                limit=self.cfg['search_frame_wait_timeout']
                # No fixed source-age cutoff. Only advancing timestamps refresh
                # receipt time; repeated old frames cannot keep this stream alive.
                if stamp<=0 or age<0 or receipt_age>limit:
                    raise RuntimeError('SEARCH_CAMERA_UNAVAILABLE: '+key+'画面没有持续更新，未继续接近 '
                        +f'(source_age={age:.3f}s update_gap={receipt_age:.3f}s stamp_ns={stamp})')

    def wait_search_camera(self, deadline):
        # Both streams must deliver a frame captured AFTER this stationary wait
        # starts. Processing delays may exceed 0.8s; old queued frames are not
        # accepted merely because they arrived recently.
        after=self.get_clock().now().nanoseconds
        error='尚未收到新的RGB-D帧'
        attempts=self.cfg['search_frame_retries']
        for attempt in range(attempts):
            end=min(deadline,time.monotonic()+self.cfg['search_frame_wait_timeout'])
            if time.monotonic()>=end:
                break
            self.approach_progress=dict(search_status=f'等待RGB-D更新（{attempt+1}/{attempts}）')
            self.publish_status()
            while time.monotonic()<end:
                self.check()
                try:
                    self.require_search_camera()
                    with self.lock:
                        missing=[key for key in ('rgb','depth') if self.search_frames.get(key,(0,0.))[0]<=after]
                    if not missing:
                        self.approach_progress={}
                        self.publish_status()
                        return
                    error='等待本阶段新帧：'+','.join(missing)
                except RuntimeError as exc:
                    error=str(exc)
                time.sleep(.03)
            self.get_logger().warning(f'RGB-D更新等待第{attempt+1}/{attempts}次未完成：{error}')
        self.check()
        raise RuntimeError('SEARCH_CAMERA_UNAVAILABLE: 等待新RGB-D帧重试用尽或总超时；'+error)

    def scan_for_bottle(self,deadline):
        from .visual_search import validate_scan
        self.stage('visual_search')
        end=min(deadline,time.monotonic()+self.cfg['search_scan_timeout'])
        self.wait_search_camera(end)
        while self.search_pub.get_subscription_count()==0:
            self.check()
            if time.monotonic()>=end:
                raise RuntimeError('SEARCH_SERVICE_MISSING: 网页识别服务未连接')
            time.sleep(.03)
        request_id=uuid.uuid4().hex
        after=self.get_clock().now().nanoseconds
        with self.lock:
            self.search_request_id,self.search_result=request_id,None
        request=dict(id=request_id,session=self.search_session,after_ns=after)
        self.search_pub.publish(String(data=json.dumps(request)))
        while time.monotonic()<end:
            self.check()  # A transient depth delay does not cancel an in-flight recognition.
            with self.lock:
                result=self.search_result
            if result is not None:
                visible=validate_scan(result,self.search_session,request_id,after)
                self.wait_search_camera(end)  # Renew both streams before selection or movement.
                self.get_logger().info(f'选瓶前识别：bottle_count={result["bottle_count"]} frame={result["stamp_ns"]}')
                return visible
            time.sleep(.03)
        raise RuntimeError('SEARCH_RECOGNITION_TIMEOUT: 识别超时，未把超时当作没有瓶子')

    def get_approach_controller(self):
        if self.approach_controller is None:
            if self.cfg['approach_backend'] == 'rgbd_odom_mc':
                from .rgbd_odom_controller import RGBDOdomMCController
                self.approach_controller = RGBDOdomMCController(self)
            else:
                from .visual_approach_controller import VisualApproachController
                self.approach_controller = VisualApproachController(self)
        return self.approach_controller

    def search_for_object(self,destination):
        from .visual_search import search_translation, forward_search_translation
        from .visual_approach import MeasuredTravel
        self.search_session=uuid.uuid4().hex
        deadline=time.monotonic()+self.cfg['search_timeout']
        controller=None
        try:
            self.approach_handoff(deadline)
            for step in range(3):  # observe first, then at most two bounded translations
                if self.scan_for_bottle(deadline):
                    self.get_logger().info('已发现可选水瓶，结束搜索，等待网页选瓶')
                    return
                if step==2:
                    raise RuntimeError('SEARCH_NOT_FOUND: 两段接近后仍未看到水瓶，停止搜索')
                if not self.cfg['execute']:
                    raise RuntimeError('PREVIEW_ONLY: 当前未看到水瓶，预览模式不执行搜索移动')
                controller=self.get_approach_controller()
                if step==0:
                    if controller.registered:
                        raise RuntimeError('CONTROL_RELEASE_FAILED: 前次微调源尚未释放')
                    controller.fault=''
                    controller.travel=MeasuredTravel(controller.profile.odom_noise,controller.profile.odom_speed_limit)
                    controller.purpose='search'
                controller.prepare(deadline)
                remaining=min(.5,self.cfg['approach_distance_limit'])-controller.travel.travelled
                if self.cfg['approach_backend'] == 'rgbd_odom_mc':
                    dx,dy=forward_search_translation(controller.profile,self.cfg,remaining)
                else:
                    _,current,_=controller.poses()
                    dx,dy=search_translation(current,destination,controller.profile,self.cfg,remaining)
                self.approach_progress=dict(search_step=step+1,planned_translation=[dx,dy])
                self.stage('search_approach')
                try:
                    moved=controller.move(dx,dy,deadline,remaining)
                except RuntimeError as exc:
                    # A search segment can stop at the existing approach
                    # distance boundary after the robot has already moved.
                    # Keep the completed odometry in the shared search budget
                    # and let the next loop re-scan the new view.  Previously
                    # this exception escaped immediately, disabling the web
                    # grasp even when the bottle was visible after the stop.
                    reason = str(exc)
                    if not reason.startswith('DISTANCE_BUDGET:'):
                        raise
                    self.search_travelled=controller.travel.travelled
                    self.approach_progress.update(
                        stop_reason=reason,
                        travelled=round(self.search_travelled,3),
                        next_action='rescan')
                    self.get_logger().warning(
                        f'选瓶前搜索预算停车，累计实际位移={self.search_travelled:.3f}m；'
                        '保留任务并重新识别当前画面')
                    continue
                self.search_travelled=controller.travel.travelled
                self.get_logger().info(f'选瓶前接近第{step+1}段：实际位移={moved:.3f}m，累计={self.search_travelled:.3f}m')
        finally:
            with self.lock:
                self.search_request_id=''
                self.search_result=None
            if controller is not None and not controller.registered:
                controller.purpose='align'

    def approach_selected_bottle(self):
        if self.cfg['approach_backend'] == 'rgbd_odom_mc':
            return self.approach_fixed_clearance()
        from .visual_approach import approach_candidates, region_error, MeasuredTravel, short_stop_target
        from .approach_grasp_preview import GraspPreview
        self.stage('approach_assessment')
        deadline = time.monotonic()+self.cfg['approach_timeout']
        self.approach_handoff(deadline)
        self.approach_progress = {}
        after = self.get_clock().now().nanoseconds
        previous_error = None
        for step in range(self.cfg['approach_max_steps']+1):
            self.stage('approach_assessment')
            msg = self.fresh_selected_observation(after, deadline)
            if time.monotonic() >= deadline:
                raise RuntimeError('TIME_BUDGET: 视觉微调时间预算耗尽')
            age = (self.get_clock().now().nanoseconds-self.stamp_ns(msg.header))/1e9
            if target_is_grasp_ready(msg, self.cfg, age):
                return
            xyz = (msg.vector.x, msg.vector.y, msg.vector.z)
            controller = self.get_approach_controller()
            profile = controller.profile
            rgbd_mc = self.cfg['approach_backend'] == 'rgbd_odom_mc'
            if step == 0:
                if controller.registered:
                    raise RuntimeError('CONTROL_RELEASE_FAILED: 前次微调输入源尚未释放')
                controller.fault = ''
                controller.travel = MeasuredTravel(profile.odom_noise,profile.odom_speed_limit)
            error = region_error(xyz,self.cfg)
            if previous_error is not None and previous_error-error<=2*profile.vision_noise:
                raise RuntimeError('NO_PROGRESS: 底盘调整后水瓶未有效接近抓取范围')
            if step == self.cfg['approach_max_steps']:
                raise RuntimeError('STEP_BUDGET: 微调段数用尽，水瓶仍不可抓取')
            self.approach_handoff(deadline)
            controller.prepare(deadline)
            if self.approach_preview is None:
                self.approach_preview = GraspPreview(self,self.cfg['approach_grasp_config'])
            arm = self.read_arm()
            remaining = self.cfg['approach_distance_limit']-self.search_travelled-controller.travel.travelled-2*profile.odom_noise
            candidates = approach_candidates(xyz,self.cfg)
            failure = 'GRASP_UNREACHABLE: 没有通过检查的可抓取站位'
            segment = None
            for dx,dy,predicted in candidates:
                self.check()
                if time.monotonic()>=deadline:
                    raise RuntimeError('TIME_BUDGET: 可抓取站位规划超时')
                length = math.hypot(dx,dy)
                if length+2*profile.odom_noise>remaining:
                    failure = 'DISTANCE_BUDGET: 可抓取站位超出剩余路程预算'
                    continue
                try:
                    direction = profile.direction(dx,dy,self.cfg['approach_max_speed'])
                    early_target = None if rgbd_mc else short_stop_target(predicted,dx,dy,
                        profile.stopping_margin(direction)+profile.position_tolerance+2*profile.vision_noise,self.cfg)
                    bound = min(self.cfg['approach_step_limit'],remaining)
                    amount = min(length,bound-2*profile.odom_noise-getattr(profile,'distance_reserve',0.))
                    if amount<max(direction['min_distance'],profile.stopping_margin(direction)+profile.position_tolerance):
                        raise RuntimeError('STEP_TOO_SMALL: 无法在剩余空间内完成可控起停')
                    if not rgbd_mc:
                        _,world,_ = controller.poses()
                        controller.clearance(world,dx,dy)
                    self.approach_preview.check(predicted,arm,
                        lambda:self.stop.is_set() or time.monotonic()>=deadline)
                    if early_target is not None:
                        self.approach_preview.check(early_target,arm,
                            lambda:self.stop.is_set() or time.monotonic()>=deadline)
                    segment = (dx*amount/length,dy*amount/length)
                    break
                except RuntimeError as exc:
                    failure = str(exc)
            if segment is None:
                raise RuntimeError(failure)
            # IK may take time. Never move using an observation taken before a long solve.
            latest = self.fresh_selected_observation(self.stamp_ns(msg.header),deadline)
            self.get_logger().info(f'规划后目标观测：xyz={(latest.vector.x,latest.vector.y,latest.vector.z)}')
            self.approach_progress = dict(step=step+1,bottle_xyz=list(xyz),
                planned_translation=list(segment),travelled=round(controller.travel.travelled,3))
            self.stage('visual_align')
            move_options = {'target': predicted} if rgbd_mc else {}
            moved = controller.move(*segment,deadline,remaining,**move_options)
            self.get_logger().info(f'MC 微调第{step+1}段实际位移={moved:.3f}m，累计={controller.travel.travelled:.3f}m')
            previous_error = error
            after = self.get_clock().now().nanoseconds
        raise RuntimeError('视觉微调未完成')

    def approach_fixed_clearance(self, observation=None):
        from .rgbd_odom_policy import clearance_target, correction_target, clearance_segment, target_in_odom, target_in_body
        from .visual_approach import MeasuredTravel
        controller = self.get_approach_controller()
        controller.fixed_target = None
        self.stage('approach_assessment')
        if observation is None:
            self.approach_deadline = time.monotonic()+self.cfg['approach_timeout']
            self.approach_steps = 0
        deadline = self.approach_deadline
        self.approach_handoff(deadline)
        self.approach_progress = {}
        if controller.registered:
            raise RuntimeError('CONTROL_RELEASE_FAILED: 前次微调源尚未释放')
        controller.fault = ''
        p = controller.profile
        if observation is None:
            controller.travel = MeasuredTravel(p.odom_noise,p.odom_speed_limit)
        origin, xyz = controller.capture_target(deadline, observation)
        target = (clearance_target if observation is None else correction_target)(xyz,self.cfg)
        # Preserve planner intent across odometry transforms and body sway.
        # correction_target retains the exact observed X when forward reach
        # is already sufficient; transformed dx need not remain exactly zero.
        lateral_correction = observation is not None and target[0] == xyz[0]
        goal = target_in_odom((xyz[0]-target[0],xyz[1]-target[1],0.),origin)
        self.get_logger().info(f'单次定位已保存：物品身体坐标={xyz}，前缘间距='
            f'{xyz[0]-self.cfg["approach_body_front"]:.3f}m，目标间距='
            f'{target[0]-self.cfg["approach_body_front"]:.3f}m；目标身体坐标={target}；后续只按腿部里程计接近')
        self.publish_status()  # Tell the viewer to pause image tracking.
        while True:
            self.check()
            if time.monotonic() >= deadline:
                raise RuntimeError('TIME_BUDGET: 单次定位接近超时')
            current, _, stamp = controller.poses()
            controller.travel.update(current,stamp)
            dx, dy, _ = target_in_body(goal,current)
            predicted = target_in_body(controller.fixed_target,current)
            error = math.hypot(dx,dy)
            if error <= p.position_tolerance:
                self.get_logger().info('单次定位接近到位：已释放MC输入源，抓取前将重新核对目标')
                return
            if self.approach_steps == self.cfg['approach_max_steps']:
                raise RuntimeError('STEP_BUDGET: 单次定位接近段数用尽')
            if dx < -p.position_tolerance:
                raise RuntimeError('TARGET_OVERSHOT: 已越过固定接近目标，未自动后退')
            remaining = self.cfg['approach_distance_limit']-self.search_travelled-controller.travel.travelled-2*p.odom_noise
            self.get_logger().info(f'接近分段规划：待移动={error:.3f}m 剩余预算={remaining:.3f}m '
                f'累计接近路径={controller.travel.travelled:.3f}m 搜索路径={self.search_travelled:.3f}m')
            segment = clearance_segment((max(0.,dx),dy,0.),(0.,0.,0.),p,self.cfg,remaining)
            if segment is None:
                return
            self.approach_handoff(deadline)
            self.approach_steps += 1
            self.approach_progress = dict(step=self.approach_steps,correction=observation is not None,
                bottle_xyz=list(predicted),target_mode='snapshot',
                front_clearance=round(predicted[0]-self.cfg['approach_body_front'],3),
                target_clearance=target[0]-self.cfg['approach_body_front'],
                planned_translation=list(segment),travelled=round(controller.travel.travelled,3))
            self.stage('visual_align')
            try:
                moved = controller.move(*segment,deadline,remaining,target=target,
                                        lateral=lateral_correction)
            except RuntimeError as exc:
                # A path-budget stop ends base approach, not necessarily grasping.
                # move() has already commanded zero and completed MC cleanup.
                # Only these movement-stop reasons may proceed to fresh RGB-D;
                # planning failures, cancellation and combined cleanup errors may not.
                reason = str(exc)
                if reason not in (
                        'DISTANCE_BUDGET: 接近实际路程达到边界',
                        'DISTANCE_BUDGET: 结束后实测路径超出预算'):
                    raise
                with controller.lock:
                    if (controller.registered or controller.streaming or controller.cleanup_error
                            or any(controller.lease[:2]) or controller.fault not in ('', reason)):
                        raise
                    controller.fault = ''  # Consume only this handled movement stop.
                controller.health(ownership=False)
                self.approach_progress.update(stop_reason=reason,
                    travelled=round(controller.travel.travelled,3),command_velocity=[0.,0.],
                    next_action='verify_grasp')
                self.get_logger().warn('接近路程预算停车，MC已释放；结束底盘接近，'
                    '转入新RGB-D抓取核对：'+reason)
                self.publish_status()
                return
            self.get_logger().info(f'MC 单次定位第{self.approach_steps}段实际位移={moved:.3f}m，累计={controller.travel.travelled:.3f}m')

    def on_reacquire_result(self, message):
        try:
            data = json.loads(message.data)
            if not isinstance(data,dict):
                return
            with self.lock:
                if self.reacquire_id and data.get('request_id') == self.reacquire_id:
                    self.reacquire_result = data
        except (ValueError,TypeError):
            return

    def reacquire_at_destination(self):
        controller = self.approach_controller
        if controller is None or controller.registered:
            raise RuntimeError('TARGET_REFRESH: MC尚未释放')
        self.reacquire_id = uuid.uuid4().hex
        self.reacquire_result = None
        after = self.get_clock().now().nanoseconds
        request = dict(request_id=self.reacquire_id,selection_id=self.selected_id,
                       after_ns=after)
        deadline = time.monotonic()+self.cfg['search_scan_timeout']+5.
        try:
            while self.reacquire_pub.get_subscription_count()==0:
                self.check()
                if time.monotonic()>=deadline:
                    raise RuntimeError('TARGET_REFRESH: 到位目标核对服务未连接')
                time.sleep(.03)
            self.reacquire_pub.publish(String(data=json.dumps(request)))
            while time.monotonic()<deadline:
                self.check()
                with self.lock:
                    result = self.reacquire_result
                if result is not None:
                    if not result.get('ok'):
                        raise RuntimeError('TARGET_REFRESH: '+str(result.get('error','到位核对失败')))
                    if (result.get('selection_id')!=self.selected_id
                            or type(result.get('stamp_ns')) is not int or result['stamp_ns']<=after):
                        raise RuntimeError('TARGET_REFRESH: 到位目标会话或图像不匹配')
                    return dict(id=result['selection_id'],stamp_ns=result['stamp_ns']),None
                time.sleep(.02)
            raise RuntimeError('TARGET_REFRESH: 到位目标核对超时，未抓取')
        finally:
            self.reacquire_id = ''

    def finalize_selection(self):
        self.stage('final_target_lock')
        if self.cfg['approach_backend']=='rgbd_odom_mc':
            data,_ = self.reacquire_at_destination()
        else:
            reply = self.call(self.lock_selection, Trigger.Request())
            if not reply.success:
                raise RuntimeError('最终水瓶锁定失败：'+reply.message)
            data = json.loads(reply.message)
        if data['id'] != self.selected_id:
            raise RuntimeError('最终目标不属于本次抓取会话')
        stamp = data['stamp_ns']
        deadline = time.monotonic()+2.
        while time.monotonic() < deadline:
            self.check()
            with self.lock:
                msg = self.vector_history.get(stamp)
            age = (self.get_clock().now().nanoseconds-stamp)/1e9
            if age > 1.0:
                break
            if msg is not None and self.forced_ready_stamp == stamp:
                xyz = (msg.vector.x,msg.vector.y,msg.vector.z)
                self.get_logger().info(f'停车后当前水瓶：xyz={xyz}；按本次新RGB-D坐标抓取或纠偏')
                if target_is_grasp_ready(msg, self.cfg, age):
                    return
                self.get_logger().info('目标未进入右手范围，使用本次观测继续站位纠偏')
                if (self.cfg['approach_backend']=='rgbd_odom_mc'
                        and msg.header.frame_id==self.cfg['base_frame']
                        and all(math.isfinite(v) for v in xyz) and -.10<=xyz[2]<=.60):
                    return msg
                raise RuntimeError('最终观测的水瓶已超出抓取范围')
            time.sleep(.02)
        with self.lock:
            status = self.depth_status_history.get(stamp)
        if status is not None and not status.success:
            detail = status.error or status.detail
            if 'no valid depth' in detail:
                raise RuntimeError('DEPTH_LOCALIZATION: 所选瓶子中心及瓶身区域没有有效深度，无法计算横移距离；'+detail)
            raise RuntimeError('DEPTH_LOCALIZATION: '+detail)
        raise RuntimeError('最终画框、深度和抓取后端未同步确认')

    def wait_for_grasp_ready(self, previous_seq):
        """Require a fresh post-selection target in the calibrated right-hand range.

        This is deliberately a gate, rather than a promise that the base has
        already moved. The visual approach controller will be inserted before
        this check; until then the robot refuses to announce or reach when the
        selected bottle is still outside the measured grasp envelope.
        """
        deadline = time.monotonic() + self.cfg["grasp_ready_timeout"]
        while time.monotonic() < deadline:
            self.check()
            message = self.target_vector
            if self.target_vector_seq > previous_seq and message is not None:
                age = time.monotonic() - self.target_vector_at
                frame = message.header.frame_id or ""
                x, y, z = (float(message.vector.x), float(message.vector.y), float(message.vector.z))
                if target_is_grasp_ready(message, self.cfg, age):
                    self.get_logger().info(
                        f"抓取就绪：新鲜目标 ({x:.3f},{y:.3f},{z:.3f}) frame={frame}")
                    return
                self.get_logger().warning(
                    f"目标尚未进入右手抓取范围：({x:.3f},{y:.3f},{z:.3f}) "
                    f"frame={frame!r} age={age:.3f}s")
                raise RuntimeError("水瓶尚未进入右手可抓取范围，未执行靠近或抓取")
            time.sleep(.05)
        raise RuntimeError("等待新鲜水瓶三维位置超时，未播报到达或执行抓取")

    def verify_arm_return(self):
        if not self.cfg["execute"]:
            return
        deadline = time.monotonic() + 5.0
        samples = 0
        while time.monotonic() < deadline:
            current = self.read_arm()
            if max(abs(a-b) for a, b in zip(current, self.held_home)) <= 0.12 and self.arm_speed <= 0.05:
                samples += 1
                if samples >= 3:
                    return
            else:
                samples = 0
            time.sleep(0.15)
        raise RuntimeError("持物回位未到达任务初始关节角，禁止返航")

    def retreat_after_grasp(self):
        """Back away at the configured direct speed before return navigation."""
        controller = self.get_approach_controller()
        self.stage('post_grasp_retreat')
        controller.retreat(self.cfg['post_grasp_retreat_distance'],
                           self.cfg['post_grasp_retreat_speed'])

    def release_right(self):
        if not self.cfg["execute"]:
            self.get_logger().info("预览完成：未发布松爪命令")
            return
        goal = ExecuteCommand.Goal()
        goal.kind = ExecuteCommand.Goal.HAND_COMMAND
        goal.hand = "right"
        goal.right_hand_position = 1.0
        goal.duration = 1.0
        self.action(self.commands, goal, 8.0, "command_handle")
        self.say("水已送到。")

    def _arm_trajectory(self, start, goal, duration, right_position, left_position):
        command = ExecuteCommand.Goal()
        command.kind = ExecuteCommand.Goal.ARM_TRAJECTORY
        command.start_arm_pos = [float(value) for value in start]
        command.goal_arm_pos = [float(value) for value in goal]
        command.duration = float(duration)
        command.hand = "both"
        command.left_hand_position = float(left_position)
        command.right_hand_position = float(right_position)
        return self.action(self.commands, command, max(15.0, float(duration) + 8.0),
                           "command_handle")

    def _wait_arm_stable(self, expected, timeout=8.0):
        if not self.cfg["execute"]:
            return
        deadline = time.monotonic() + timeout
        samples = 0
        while time.monotonic() < deadline:
            self.check()
            current = self.read_arm()
            if max(abs(a - b) for a, b in zip(current, expected)) <= 0.08 and self.arm_speed <= 0.05:
                samples += 1
                if samples >= 3:
                    return
            else:
                samples = 0
            time.sleep(0.15)
        raise RuntimeError("递送姿态未确认到位，保持夹爪闭合")

    def handover(self):
        """Extend the held bottle, release only after arrival, then retract."""
        if not self.cfg["handover_enabled"]:
            self.release_right()
            return
        if not self.cfg["execute"]:
            self.get_logger().info(
                "预览递送：右臂将执行固定伸手姿态，未发布轨迹或松爪命令"
            )
            return
        from .handover import plan_handover

        self.stage("handover_extending")
        self.mode("UPPERBODY_REMOTE_SPLIT")
        current = self.read_arm()
        goals = plan_handover(current, self.cfg)
        for index, goal in enumerate(goals, 1):
            self.get_logger().info(f"递送轨迹 {index}/{len(goals)}：右臂保持夹持")
            self._arm_trajectory(
                current, goal, self.cfg["handover_extend_duration"] / len(goals),
                self.cfg["handover_right_hold_position"], self.cfg["handover_left_position"])
            current = goal
        self._wait_arm_stable(current, timeout=10.0)
        self.stop.wait(float(self.cfg["handover_settle"]))
        self.say("水给你。", wait_for_result=True)
        self.stage("releasing")
        goal = ExecuteCommand.Goal()
        goal.kind = ExecuteCommand.Goal.HAND_COMMAND
        goal.hand = "right"
        goal.right_hand_position = 1.0
        goal.duration = float(self.cfg["handover_release_duration"])
        self.action(self.commands, goal, 8.0, "command_handle")
        self.say("水已送到。")
        self.stage("handover_retracting")
        self.stop.wait(float(self.cfg["handover_dwell"]))
        retract_target = self.held_home or self.read_arm()
        current = self.read_arm()
        self._arm_trajectory(
            current, retract_target, self.cfg["handover_retract_duration"],
            1.0, self.cfg["handover_left_position"])
        self._wait_arm_stable(retract_target, timeout=10.0)
        self.mode("STAND_DEFAULT")

    @staticmethod
    def tts_error(response):
        if response is None:
            return "无响应"
        if response.header.header.code != 0 or not response.tts_resp.is_success:
            return response.tts_resp.error_message or f"响应码={response.header.header.code}"
        return ""

    def tts_done(self, future):
        try:
            error = self.tts_error(future.result())
            if error:
                self.get_logger().warning(f"语音播报失败，任务继续：{error}")
        except Exception as exc:
            self.get_logger().warning(f"语音播报失败，任务继续：{exc}")

    def say(self, text, wait_for_result=False):
        self.get_logger().info(f"机器人回复：{text}")
        if not self.cfg["announce"] or not self.cfg["execute"]:
            return
        request = PlayTts.Request()
        request.tts_req.text = text
        request.tts_req.domain = "x2_fetch"
        request.tts_req.trace_id = f"x2_fetch_{time.time_ns()}"
        request.tts_req.priority_level.value = 4
        request.tts_req.is_interrupted = False
        if wait_for_result:
            try:
                response = self.call(self.tts, request)
                error = self.tts_error(response)
                if error:
                    self.get_logger().warning(f"语音播报失败，任务继续：{error}")
            except Exception as exc:
                if self.stop.is_set() or not rclpy.ok():
                    raise
                self.get_logger().warning(f"语音播报失败，任务继续：{exc}")
        elif self.tts.service_is_ready():
            try:
                self.tts.call_async(request).add_done_callback(self.tts_done)
            except Exception as exc:
                if self.stop.is_set() or not rclpy.ok():
                    raise
                self.get_logger().warning(f"语音播报失败，任务继续：{exc}")
        else:
            self.get_logger().warning("TTS服务不可用，任务继续")

    def on_cancel(self, request, response):
        self.stop.set()
        self.heartbeat()
        self.navigator.cancel_active()
        for handle in (self.backend_handle, self.command_handle):
            if handle:
                handle.cancel_goal_async()
        response.success, response.message = True, "已请求取消；不会自动松爪或继续返航"
        return response

    def close(self):
        self.stop.set()
        self.heartbeat()
        self.navigator.cancel_active()
        for h in (self.backend_handle, self.command_handle):
            if h:
                h.cancel_goal_async()
        if self.worker:
            self.worker.join(timeout=8.0)
        if self.approach_controller is not None:
            try:
                self.approach_controller.close()
            except Exception as exc:
                self.get_logger().error(str(exc))
        if self.web_handle is not None and not self.web_done.is_set():
            self.web_result = Grasp.Result(success=False, target=self.cfg["target"], error="任务正在停止")
            self.web_done.set()

    def destroy_node(self):
        # close() needs a live executor for motion cancellation/release replies.
        # Destroy ROS entities only after that executor has stopped taking them.
        self.server.destroy()
        self.navigator.destroy()
        return super().destroy_node()


def main():
    # Keep the ROS context alive while close() revokes motion and cancels goals.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = FetchNode()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.close()
        executor.shutdown(timeout_sec=5.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
