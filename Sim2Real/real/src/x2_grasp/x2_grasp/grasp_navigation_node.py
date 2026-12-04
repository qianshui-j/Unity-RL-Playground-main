"""One-shot grasp -> stored map point, using the official AimDK PNC interface."""

import math
import fcntl
import json
import secrets
import signal
import time
from pathlib import Path
from contextlib import contextmanager

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from action_msgs.msg import GoalStatus
from std_msgs.msg import String
from aimdk_msgs.msg import PncTaskRequest, PncTaskResponse, TaskMasterState
from aimdk_msgs.srv import GetAllJointState, GetMcAction, GetStoredMapByName, SetMcAction
from x2_arm.config import ARM_POS_ORDER
from x2_grasp.action import Grasp
from .grasp_navigation import (check_localization, navigation_status, run_sequence, stored_destination,
                               task_query_result, select_saved_task, task_site_destination,
                               NAVIGATION_RECOVERY_STATUSES)
from .rc_session import RcApp, RcSession


class GraspNavigation(Node):
    def __init__(self):
        super().__init__("x2_grasp_navigation")
        defaults = {
            "execute": False, "target": "bottle", "map_name": "", "point_id": -1,
            "grasp_action": "/x2_grasp/navigation_grasp", "max_forward_speed": 0.2,
            "target_radius": 0.25, "grasp_timeout": 180.0, "navigation_timeout": 180.0,
            "destination_source": "map_point", "task_name": "", "site_name": "",
            "retreat_distance": 0.5, "retreat_speed": 0.15, "retreat_timeout": 30.0,
            "retreat_duration": 0.0,
            "rc_em_host": "10.0.1.40",
            "start_stage": "grasp",
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.cfg = {name: self.get_parameter(name).value for name in defaults}
        if self.cfg["start_stage"] not in ("grasp", "navigation"):
            raise ValueError("start_stage must be grasp or navigation")
        if not self.cfg["map_name"].strip():
            raise ValueError("map_name is required")
        if self.cfg["destination_source"] == "map_point":
            if self.cfg["point_id"] < 0:
                raise ValueError("point_id is required for a map navigation point")
        elif self.cfg["destination_source"] == "task_site":
            if not self.cfg["task_name"].strip() or not self.cfg["site_name"].strip():
                raise ValueError("task_name and site_name are required for a saved task site")
        else:
            raise ValueError("destination_source must be map_point or task_site")
        for name in ("max_forward_speed", "target_radius", "grasp_timeout", "navigation_timeout",
                     "retreat_speed", "retreat_timeout"):
            if not math.isfinite(self.cfg[name]) or self.cfg[name] <= 0:
                raise ValueError(f"Invalid {name}")
        if self.cfg["max_forward_speed"] > 0.5 or self.cfg["target_radius"] < 0.25:
            raise ValueError("Speed must be <= 0.5 m/s; target_radius must be >= 0.25 m")
        if not math.isfinite(self.cfg["retreat_distance"]) or not 0 <= self.cfg["retreat_distance"] <= 0.5:
            raise ValueError("retreat_distance must be between 0 and 0.5 m")
        if self.cfg["retreat_speed"] > 0.8:
            raise ValueError("retreat_speed must be <= 0.8 m/s")
        if not math.isfinite(self.cfg["retreat_duration"]) or not 0 <= self.cfg["retreat_duration"] <= 3.0:
            raise ValueError("retreat_duration must be between 0 and 3 seconds")
        self.stopping = False
        self.state = None
        self.state_time = 0.0
        self.state_count = 0
        self.nav_reply = None
        self.nav_error = None
        self.nav_status = None
        self.nav_active = False
        self.nav_request = None
        self.last_nav_task_id = 0
        self.grasp_goal = None
        self.grasp_send = None
        self.grasp_result = None
        self.query_id = None
        self.query_reply = None
        self.query_error = None
        event_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        request_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                                 durability=DurabilityPolicy.VOLATILE)
        self.nav_pub = self.create_publisher(PncTaskRequest, "/aima/te/pnc_task_request", request_qos)
        self.nav_sub = self.create_subscription(PncTaskResponse, "/aima/pnc/pnc_task_response",
                                                self.on_navigation, event_qos)
        self.state_sub = self.create_subscription(TaskMasterState, "/task_master/state",
                                                  self.on_state, event_qos)
        if self.cfg["destination_source"] == "task_site":
            self.task_pub = self.create_publisher(String, "/task_master/request_json", request_qos)
            self.task_sub = self.create_subscription(String, "/task_master/response_json",
                                                     self.on_task_query, event_qos)
        self.map_client = self.service(GetStoredMapByName, "GetStoredMapByName")
        self.get_mode = self.service(GetMcAction, "GetMcAction")
        self.set_mode = self.service(SetMcAction, "SetMcAction")
        self.joints = self.service(GetAllJointState, "GetAllJointState")
        self.grasp_client = ActionClient(self, Grasp, self.cfg["grasp_action"])
        from .high_level_retreat import HighLevelRetreat
        self.walker = HighLevelRetreat(self)
        self.walking = False
        self.rc_session = None

    def service(self, kind, name):
        return self.create_client(kind, "/aimdk_5Fmsgs/srv/" + name)

    def log(self, text):
        self.get_logger().info(text)

    def on_state(self, msg):
        self.state, self.state_time = msg, time.monotonic()
        self.state_count += 1

    def on_navigation(self, msg):
        if not self.nav_active:
            return
        try:
            result = navigation_status(msg, self.nav_request.task_id, self.nav_request.map_id,
                                       self.nav_request.task_type)
            if result is not None:
                if msg.task_status != self.nav_status:
                    if msg.task_status in NAVIGATION_RECOVERY_STATUSES:
                        self.log(f"Official PNC {NAVIGATION_RECOVERY_STATUSES[msg.task_status]} "
                                 f"status={msg.task_status}; waiting for official recovery "
                                 "within original navigation timeout")
                    elif msg.task_status == 1 and self.nav_status in NAVIGATION_RECOVERY_STATUSES:
                        self.log("Official PNC RUNNING after recovery")
                    self.nav_status = msg.task_status
                # Preserve terminal success even if duplicate RUNNING arrives afterwards.
                self.nav_reply = bool(self.nav_reply) or result
        except RuntimeError as exc:
            self.nav_error = exc

    def on_task_query(self, msg):
        if self.query_id is None:
            return
        try:
            reply = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if not isinstance(reply, dict) or reply.get("id") != self.query_id:
            return
        try:
            result = task_query_result(reply, self.query_id)
            if result is not None:
                self.query_reply = result
        except (ValueError, RuntimeError) as exc:
            self.query_error = exc

    def query_tasks(self, map_id, task_id=None):
        self.wait(lambda: self.task_pub.get_subscription_count() > 0 and
                  self.count_publishers("/task_master/response_json") > 0,
                  10.0, "Official saved-task query endpoints unavailable")
        self.query_id = secrets.randbelow(2**32 - 1) + 1
        self.query_reply = self.query_error = None
        query = {"type": 0 if task_id is None else 2, "map_id": str(map_id)}
        if task_id is not None:
            query["task_id"] = str(task_id)
        request = String()
        request.data = json.dumps({"id": self.query_id, "source": "x2_grasp",
                                  "task_get_fix_line_intro_task_list_with_map_id": query})
        self.task_pub.publish(request)
        try:
            self.wait(lambda: self.query_reply is not None or self.query_error is not None,
                      10.0, "Official saved-task query timed out")
            if self.query_error is not None:
                raise self.query_error
            return self.query_reply
        finally:
            self.query_id = None

    def saved_task_destination(self, map_id, task_id=None):
        # Map listing returns metadata only. TYPE_TARGET_TASK_ID returns site poses.
        if task_id is None:
            metadata = select_saved_task(self.query_tasks(map_id), map_id, self.cfg["task_name"])
            task_id = int(metadata["params_id"])
        profile = select_saved_task(self.query_tasks(map_id, task_id), map_id, self.cfg["task_name"])
        if int(profile["params_id"]) != task_id or profile.get("map_name") != self.cfg["map_name"]:
            raise RuntimeError("Saved task identity changed during lookup")
        return task_site_destination(profile, map_id, self.cfg["site_name"])

    def wait(self, predicate, seconds, label, *, cleanup=False):
        deadline = time.monotonic() + seconds
        while True:
            if not rclpy.ok() or (self.stopping and not cleanup):
                raise RuntimeError("Sequence interrupted")
            if predicate():
                return
            if time.monotonic() >= deadline:
                raise TimeoutError(label)
            rclpy.spin_once(self, timeout_sec=0.05)

    def call(self, client, request, seconds=10.0):
        self.wait(client.service_is_ready, seconds, f"Service unavailable: {client.srv_name}")
        future = client.call_async(request)
        self.wait(future.done, seconds, f"Service timeout: {client.srv_name}")
        return future.result()

    def prepare(self):
        self.wait(lambda: self.state_count >= 2, 15.0, "No live official task engine state")
        if self.cfg["destination_source"] == "task_site":
            if self.state.loc_map_name != self.cfg["map_name"] or self.state.loc_map_id <= 0:
                raise RuntimeError("Localize in the configured map before starting")
            self.check_state(self.state.loc_map_id, idle=True)
            destination = self.saved_task_destination(self.state.loc_map_id)
            self.log(f"Saved task {self.cfg['task_name']!r} id={destination.saved_task_id}; "
                     f"site name={destination.site_name!r}, internal ID={destination.point_id}")
        else:
            req = GetStoredMapByName.Request()
            req.map_name = self.cfg["map_name"]
            req.header.stamp = self.get_clock().now().to_msg()
            destination = stored_destination(self.call(self.map_client, req), self.cfg["point_id"])
        self.log(f"Saved destination: map={destination.map_id}, point={destination.point_id}, "
                 f"x={destination.x:.3f}, y={destination.y:.3f}, yaw={destination.yaw:.3f}")
        self.check_ready(destination)
        if self.cfg["execute"] or self.cfg["start_stage"] == "navigation":
            # Read-only capability checks before any grasp/mode command.
            self.walker.preflight()
            RcApp(self.cfg["rc_em_host"]).status()
        if self.cfg["start_stage"] == "grasp":
            self.wait(self.grasp_client.server_is_ready, 45.0, "Grasp Action unavailable")
        return destination

    def check_ready(self, destination):
        if destination.saved_task_id:
            current = self.saved_task_destination(destination.map_id, destination.saved_task_id)
            if current != destination:
                raise RuntimeError("Saved destination was edited; restart the sequence to review it")
        self.wait(lambda: self.nav_pub.get_subscription_count() > 0 and
                  self.count_publishers("/aima/pnc/pnc_task_response") > 0,
                  10.0, "Official PNC navigation endpoints are unavailable")
        if self.walking:
            self.walker.wait_for_navigation_feedback()
        self.check_state(destination.map_id, idle=True)

    def check_state(self, map_id, *, idle):
        if self.walking:
            self.walker.health()
            self.rc_session.check()
        if self.state is None or time.monotonic() - self.state_time > 3.0:
            raise RuntimeError("Official task engine state is stale")
        check_localization(self.state, map_id, idle=idle)

    def switch_mode(self, desired):
        allowed = ("STAND_DEFAULT", "UPPERBODY_REMOTE_SPLIT")
        if desired not in allowed:
            raise ValueError(f"Unsupported mode: {desired}")
        allowed_current = allowed + (("LOCOMOTION_DEFAULT",) if desired == "STAND_DEFAULT" else ())

        def current():
            reply = self.call(self.get_mode, GetMcAction.Request())
            if reply.header.code != 0:
                raise RuntimeError(f"GetMcAction failed: {reply.header.code}")
            return reply.info
        deadline = time.monotonic() + 15.0
        last_rejection = ""
        while True:
            self.wait(lambda: True, 1.0, "Mode switch interrupted")
            info = current()
            if info.action_desc == desired and info.status.value == 100:
                return
            if info.action_desc not in allowed_current or info.status.value not in (100, 200, 300):
                raise RuntimeError(f"Unexpected mode: {info.action_desc}/{info.status.value}")
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(f"Mode switch timed out: {desired}; "
                                   f"current={info.action_desc}/{info.status.value}; {last_rejection}")
            self.read_joints()
            if info.status.value == 100:
                req = SetMcAction.Request()
                req.header.stamp = self.get_clock().now().to_msg()
                req.source = "x2_arm"
                req.command.action_desc = desired
                reply = self.call(self.set_mode, req).response
                if reply.header.code == 0 and reply.status.value == 1:
                    break
                last_rejection = (f"Mode switch rejected: {desired}; code={reply.header.code}, "
                                  f"status={reply.status.value}, message={getattr(reply, 'message', '')}")
                if reply.header.code != 9:
                    raise RuntimeError(last_rejection)
                self.log(f"{last_rejection}; waiting for the current motion to finish")
            until = min(deadline, time.monotonic() + 0.5)
            self.wait(lambda: time.monotonic() >= until, 1.0, "Mode retry interrupted")
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            info = current()
            if info.action_desc == desired and info.status.value == 100:
                self.log(f"Mode confirmed: {desired}")
                return
            if info.action_desc not in allowed_current or info.status.value not in (100, 200, 300):
                raise RuntimeError(f"Unexpected mode: {info.action_desc}/{info.status.value}")
            self.read_joints()
            until = time.monotonic() + 0.2
            self.wait(lambda: time.monotonic() >= until, 1.0, "Mode polling interrupted")
        raise TimeoutError(f"Mode did not reach RUNNING: {desired}")

    def read_joints(self):
        reply = self.call(self.joints, GetAllJointState.Request())
        # AimDK's misspelled `reponse` is explicitly unused in this service.
        joints = {j.name: j for j in reply.arm_joints}
        if len(reply.arm_joints) != 14 or set(joints) != set(ARM_POS_ORDER):
            raise RuntimeError("Expected all 14 arm joints")
        if any(j.error_code or not all(math.isfinite(v) for v in (j.position, j.velocity, j.effort))
               for j in joints.values()):
            raise RuntimeError("Arm joint fault or invalid telemetry")
        return joints

    def grasp(self):
        self.log("Starting grasp" if self.cfg["execute"] else "Starting grasp preview")
        goal = Grasp.Goal()
        goal.target = self.cfg["target"]
        self.wait(lambda: True, 1.0, "Grasp interrupted")
        def feedback(message):
            self.log(f"Grasp stage: {message.feedback.stage}; {message.feedback.detail}")
        future = self.grasp_client.send_goal_async(goal, feedback_callback=feedback)
        self.grasp_send = future
        self.wait(future.done, 10.0, "Grasp goal acknowledgement timeout")
        self.grasp_goal = future.result()
        if not self.grasp_goal.accepted:
            raise RuntimeError("Grasp goal rejected")
        self.grasp_result = self.grasp_goal.get_result_async()
        self.wait(self.grasp_result.done, self.cfg["grasp_timeout"], "Grasp timeout")
        result = self.grasp_result.result()
        if result.status != GoalStatus.STATUS_SUCCEEDED or not result.result.success:
            raise RuntimeError(f"Grasp unsuccessful: {result.result.error}")

    def wait_for_return(self, initial):
        # The upstream action reports command completion, not measured arrival.
        deadline, settled_since = time.monotonic() + 15.0, None
        while time.monotonic() < deadline:
            joints = self.read_joints()
            settled = all(abs(j.position - initial[name].position) <= 0.10 and abs(j.velocity) <= 0.10
                          for name, j in joints.items())
            settled_since = (settled_since or time.monotonic()) if settled else None
            if settled_since is not None and time.monotonic() - settled_since >= 1.0:
                return
            until = time.monotonic() + 0.1
            self.wait(lambda: time.monotonic() >= until, 1.0, "Joint settling interrupted")
        raise TimeoutError("Arm did not settle at its pre-grasp posture; navigation blocked")

    def make_navigation_request(self, destination):
        """Build without publishing, allowing on-robot serialization checks."""
        req = PncTaskRequest()
        req.task_type, req.task_request, req.pnc_mode = 2, 1, 0
        self.last_nav_task_id = max(time.time_ns() // 1_000_000, self.last_nav_task_id + 1)
        req.task_id, req.map_id = self.last_nav_task_id, destination.map_id
        req.header.stamp = req.header.meas_stamp = self.get_clock().now().to_msg()
        req.header.frame_id = "map"
        req.target_pose.header.stamp = req.header.stamp
        req.target_pose.header.frame_id = "map"
        req.target_pose.pose.position.x, req.target_pose.pose.position.y = destination.x, destination.y
        req.target_pose.pose.orientation.z = math.sin(destination.yaw / 2.0)
        req.target_pose.pose.orientation.w = math.cos(destination.yaw / 2.0)
        req.target_pose_radius = self.cfg["target_radius"]
        req.max_forward_speed = self.cfg["max_forward_speed"]
        return req

    @contextmanager
    def walking_session(self):
        timeout = self.cfg["retreat_timeout"] + self.cfg["navigation_timeout"] + 90
        with RcSession(self.cfg["rc_em_host"], timeout, self.log) as session:
            self.rc_session = session
            self.walking = True
            try:
                yield
            finally:
                try:
                    self.cleanup_motion()
                finally:
                    self.walking = False
                    self.rc_session = None

    def retreat(self, destination):
        if self.cfg["retreat_distance"] == 0:
            return
        duration = self.cfg.get("retreat_duration", 0.0)
        target = f"{duration:.2f} s" if duration else f"{self.cfg['retreat_distance']:.2f} m"
        speed_label = "fixed command" if duration else "speed cap"
        self.log(f"High-level retreat {target}; "
                 f"{speed_label} {self.cfg['retreat_speed']:.2f} m/s")
        self.walker.run(destination)

    def navigate(self, destination):
        self.run_navigation_request(self.make_navigation_request(destination),
                                    self.cfg["navigation_timeout"], "Official navigation")

    def run_navigation_request(self, req, timeout, label):
        # A retreat FINISHED (or delayed duplicate) must never complete the next leg.
        self.nav_reply = self.nav_error = None
        self.nav_status = None
        self.nav_request, self.nav_active = req, True
        self.log(f"Starting official PNC task {req.task_id}, type={req.task_type}; obstacle avoidance enabled")
        self.wait(lambda: True, 1.0, "Navigation interrupted")
        self.nav_pub.publish(req)
        started = time.monotonic()
        def finished():
            self.check_state(req.map_id, idle=False)
            if self.nav_error is not None:
                raise self.nav_error
            if self.nav_reply is None and time.monotonic() - started > 10.0:
                raise TimeoutError("No acknowledgement for this PNC task")
            return self.nav_reply is True
        self.wait(finished, timeout, f"{label} timeout")
        self.nav_active = False
        self.log(f"{label} FINISHED")

    def cleanup_motion(self):
        # A failed velocity cleanup must not prevent cancelling a PNC/Grasp task.
        try:
            self.walker.cleanup()
        finally:
            self.cleanup_tasks()

    def cleanup_tasks(self):
        if self.nav_active:
            self.nav_request.task_request = 2
            # BEST_EFFORT STOP is idempotent; repeat for delivery, never replay START.
            for _ in range(3):
                self.nav_request.header.stamp = self.get_clock().now().to_msg()
                self.nav_pub.publish(self.nav_request)
                rclpy.spin_once(self, timeout_sec=0.1)
            self.get_logger().warning("Sent STOP for this PNC task; physical stop is not independently confirmed")
            self.nav_active = False
        if self.grasp_goal is None and self.grasp_send is not None:
            self.wait(self.grasp_send.done, 3.0, "Grasp acceptance remains unknown", cleanup=True)
            self.grasp_goal = self.grasp_send.result()
            if self.grasp_goal.accepted:
                self.grasp_result = self.grasp_goal.get_result_async()
        if self.grasp_goal is not None and self.grasp_result is not None and not self.grasp_result.done():
            self.grasp_goal.cancel_goal_async()
            self.wait(self.grasp_result.done, 5.0, "Grasp cancellation unconfirmed", cleanup=True)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    lock = None
    exit_code = 0
    try:
        node = GraspNavigation()
        if node.cfg["execute"]:
            lock_dir = Path.home() / ".local/state/x2-grasp"
            lock_dir.mkdir(parents=True, exist_ok=True)
            lock = (lock_dir / "grasp-navigation.lock").open("a")
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise RuntimeError("Another grasp/navigation sequence is already running")
        def stop(_signum, _frame):
            node.stopping = True
        signal.signal(signal.SIGINT, stop)
        signal.signal(signal.SIGTERM, stop)
        node.log(f"Workflow start: stage={node.cfg['start_stage']}; execute={node.cfg['execute']}")
        run_sequence(node, execute=node.cfg["execute"], start_stage=node.cfg["start_stage"])
        node.log("Grasp/navigation workflow complete" if node.cfg["execute"]
                 else "Workflow preview complete; no motion was sent")
    except Exception as exc:
        exit_code = 1
        if node is not None:
            node.get_logger().error(str(exc))
        else:
            print(f"Cannot initialize grasp/navigation: {exc}", flush=True)
    finally:
        if node is not None:
            try:
                node.cleanup_motion()
            except Exception as exc:
                exit_code = 1
                node.get_logger().error(f"Cleanup incomplete: {exc}")
            node.destroy_node()
        if lock is not None:
            lock.close()
        rclpy.shutdown()
    raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
