"""Timed or distance-based AimDK retreat; navigation remains the official PNC."""
import math
import time
from collections import deque

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from aimdk_msgs.msg import JointStateArray, McCommonState, McLocomotionVelocity, McInputAction
from aimdk_msgs.srv import SetMcInputSource, GetMcAction
from x2_arm.config import ARM_POS_ORDER
from .retreat_control import displacement, check_envelope, needs_settle, arrived, command


class HighLevelRetreat:
    def __init__(self, node):
        self.node = node
        self.samples = {}
        self.fault = None
        self.active = self.registered = False
        self.source = "x2.retreat." + str(time.time_ns())
        self.client = node.service(SetMcInputSource, "SetMcInputSource")
        self.pub = node.create_publisher(McLocomotionVelocity, "/aima/mc/locomotion/velocity", 10)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subs = []
        for key, kind, topic in (
            ("odom", Odometry, "/slam/lidar_odom"),
            ("leg", Odometry, "/aima/mc/leg_odometry"),
            ("mc", McCommonState, "/aima/mc/common/state"),
            ("arm", JointStateArray, "/aima/hal/joint/arm/state"),
        ):
            self.subs.append(node.create_subscription(kind, topic,
                lambda msg, key=key: self.receive(key, msg), qos))
        self.subs.append(node.create_subscription(McLocomotionVelocity,
            "/aima/mc/locomotion/velocity", self.foreign, qos))

    def receive(self, key, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        if key in self.samples and stamp <= self.samples[key][2]:
            return
        self.samples[key] = (msg, time.monotonic(), stamp)
        if key == "arm":
            if len(msg.joints) != 14 or {j.name for j in msg.joints} != set(ARM_POS_ORDER):
                self.fault = "Incomplete arm feedback"
            if any(j.error_code or not all(math.isfinite(v) for v in (j.position, j.velocity, j.effort))
                   for j in msg.joints):
                self.fault = "Arm fault or invalid telemetry"

    def foreign(self, msg):
        if self.active and msg.source != self.source:
            self.fault = "Another input sent velocity (including stop): " + msg.source

    def health(self):
        if self.fault:
            raise RuntimeError(self.fault)
        now = time.monotonic()
        timed = self.node.cfg.get("retreat_duration", 0.0) > 0
        keys = ("mc", "arm") if timed else ("odom", "leg", "mc", "arm")
        for key in keys:
            limit = .5
            if key not in self.samples or now - self.samples[key][1] > limit:
                raise RuntimeError("Stale " + key + " feedback")
            if not timed:
                ros_now = self.node.get_clock().now().nanoseconds / 1e9
                age = ros_now - self.samples[key][2]
                if not -.2 <= age <= limit:
                    raise RuntimeError(f"Stale/invalid source timestamp: {key}, age={age:.3f}s, limit={limit:.3f}s")
        if timed and self.active:
            info = self.samples["mc"][0].action_info
            if (info.action_desc not in ("STAND_DEFAULT", "LOCOMOTION_DEFAULT")
                    or info.status.value not in (100, 200)):
                raise RuntimeError(f"Unexpected retreat mode: {info.action_desc}/{info.status.value}")

    def preflight(self):
        def ready():
            try:
                self.health()
                return True
            except RuntimeError as exc:
                if str(exc).startswith("Stale"):
                    return False
                raise
        self.node.wait(ready, 10, "Fresh walking feedback unavailable")
        self.node.wait(self.client.service_is_ready, 5, "MC input-source service unavailable")
        self.node.wait(lambda: self.pub.get_subscription_count() > 0, 5, "MC velocity receiver unavailable")
        bound = self.samples["mc"][0].speed_status.forward_bounds.min_value
        if not math.isfinite(bound) or bound > -self.node.cfg["retreat_speed"]:
            raise RuntimeError("MC speed bounds do not allow configured retreat speed")
        if not self.node.cfg.get("retreat_duration", 0.0):
            self.pose()
            self.leg_position()

    def wait_for_navigation_feedback(self):
        if self.active or self.registered:
            raise RuntimeError("Release the retreat input before waiting for navigation feedback")
        timed = self.node.cfg.get("retreat_duration", 0.0) > 0
        keys = ("mc", "arm") if timed else ("odom", "leg", "mc", "arm")
        previous_stamps = {key: self.samples[key][2] for key in keys if key in self.samples}

        def ready():
            try:
                self.health()
            except RuntimeError as error:
                if str(error).startswith("Stale"):
                    return False
                raise
            if any(key in previous_stamps and self.samples[key][2] <= previous_stamps[key]
                   for key in keys):
                return False
            info = self.samples["mc"][0].action_info
            if info.action_desc != "STAND_DEFAULT" or info.status.value != 100:
                raise RuntimeError("Standing handoff not confirmed")
            if timed:
                return True
            self.pose()
            self.leg_position()
            return self.measured_speed() <= .03

        label = "control" if timed else "stationary"
        self.node.log(f"Waiting up to 3 s for fresh {label} feedback before navigation")
        self.node.wait(ready, 3.0, f"Fresh {label} feedback unavailable before navigation")
        self.node.log(f"Fresh {label} feedback confirmed before navigation")

    def pose(self):
        msg = self.samples["odom"][0]
        if msg.header.frame_id != "map" or msg.child_frame_id != "torso_link":
            raise RuntimeError("Unexpected SLAM odometry frames")
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        norm = sum(v*v for v in (q.x, q.y, q.z, q.w))
        if not math.isfinite(norm) or abs(norm - 1) > .02:
            raise RuntimeError("Invalid torso quaternion")
        result = (p.x, p.y, math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z)))
        if not all(math.isfinite(v) for v in result):
            raise RuntimeError("Invalid torso pose")
        return result

    def leg_position(self):
        msg = self.samples["leg"][0]
        if msg.header.frame_id != "leg_odom" or msg.child_frame_id != "lidar_imu_chest_front":
            raise RuntimeError("Unexpected leg odometry frames")
        p = msg.pose.pose.position
        if not all(math.isfinite(v) for v in (p.x, p.y)):
            raise RuntimeError("Invalid leg odometry")
        return p.x, p.y

    def measured_speed(self):
        v = self.samples["odom"][0].twist.twist.linear
        if not all(math.isfinite(x) for x in (v.x, v.y, v.z)):
            raise RuntimeError("Invalid measured velocity")
        return math.hypot(v.x, v.y)

    def tick(self, destination):
        end = time.monotonic() + .02
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.005)
        if self.node.stopping or not rclpy.ok():
            raise RuntimeError("Retreat interrupted")
        self.health()
        if self.node.cfg.get("retreat_duration", 0.0):
            session = getattr(self.node, "rc_session", None)
            if session is not None:
                session.check()
        else:
            self.node.check_state(destination.map_id, idle=True)

    def send(self, value):
        msg = McLocomotionVelocity()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.source = self.source
        msg.forward_velocity = float(value)
        self.pub.publish(msg)

    def input_action(self, value):
        req = SetMcInputSource.Request()
        req.request.header.stamp = self.node.get_clock().now().to_msg()
        req.action.value = value
        req.input_source.name = self.source
        req.input_source.priority = 40
        req.input_source.timeout = 300
        reply = self.node.call(self.client, req, seconds=3)
        if reply.response.header.code:
            raise RuntimeError("MC input action rejected: " + str(reply.response.header.code))
        self.node.log(f"MC input action {value} confirmed for {self.source}")

    def standing(self):
        reply = self.node.call(self.node.get_mode, GetMcAction.Request())
        if reply.header.code or reply.info.action_desc != "STAND_DEFAULT" or reply.info.status.value != 100:
            raise RuntimeError("Standing handoff not confirmed")

    def stable_start(self, destination):
        start = self.pose()
        end = time.monotonic() + 1
        while time.monotonic() < end:
            self.tick(destination)
            p, lateral, turn = displacement(start, self.pose())
            if math.hypot(p, lateral) > .015 or abs(turn) > .03 or self.measured_speed() > .03:
                raise RuntimeError("Robot is not stationary before retreat")
        return self.pose()

    def run(self, destination):
        distance, cap = self.node.cfg["retreat_distance"], self.node.cfg["retreat_speed"]
        duration = self.node.cfg.get("retreat_duration", 0.0)
        if duration:
            self.run_timed(destination, duration, cap)
            return
        self.preflight()
        self.standing()
        start = self.stable_start(destination)
        self.node.log(f"Retreat reference: map={destination.map_id}, pose={start}")
        leg_start = self.leg_position()
        began = last_log = time.monotonic()
        history = deque()
        previous = start
        acquired = False
        try:
            # Mark attempted registration too: a timed-out ADD may have succeeded.
            self.registered = True
            self.input_action(McInputAction.INPUTACTION_ADD)
            self.input_action(McInputAction.INPUTACTION_ENABLE)
            self.active = True
            began = time.monotonic()
            while True:
                self.tick(destination)
                now = time.monotonic()
                owned = self.samples["mc"][0].input_source.name == self.source
                if not owned and (acquired or now - began > .4):
                    raise RuntimeError("Lost velocity input ownership")
                acquired = acquired or owned
                current = self.pose()
                if math.hypot(current[0]-previous[0], current[1]-previous[1]) > .10:
                    raise RuntimeError("SLAM odometry jumped")
                previous = current
                progress, lateral, turn = displacement(start, current)
                check_envelope(progress, lateral, turn, distance)
                leg = self.leg_position()
                leg_distance = math.hypot(leg[0]-leg_start[0], leg[1]-leg_start[1])
                if abs(leg_distance - math.hypot(current[0]-start[0], current[1]-start[1])) > .15:
                    raise RuntimeError("Leg and SLAM odometry disagree")
                stamp = self.samples["odom"][2]
                if not history or stamp > history[-1][0]:
                    history.append((stamp, progress))
                    while len(history) > 2 and stamp - history[0][0] > .35:
                        history.popleft()
                estimated_speed = 0.0
                if len(history) > 1:
                    estimated_speed = max(0.0, (progress-history[0][1])/(stamp-history[0][0]))
                if now - began > self.node.cfg["retreat_timeout"] or (now - began > 3 and progress < .015):
                    raise TimeoutError("Retreat timeout or no progress")
                velocity = command(progress, distance, cap, now-began,
                                   max(estimated_speed, self.measured_speed()))
                if needs_settle(lateral, turn):
                    self.node.log("Retreat deviation: stopping and checking final settled position")
                    velocity = 0.0
                self.send(velocity)
                if now - last_log >= .25:
                    self.node.log(f"Retreat progress={progress:.3f} lateral={lateral:.3f} "
                                  f"yaw={turn:.3f} command={velocity:.3f}")
                    last_log = now
                if velocity == 0:
                    break
            self.settle(destination, start, leg_start, distance)
        finally:
            self.cleanup()
        self.node.wait(lambda: self.samples["mc"][0].action_info.action_desc == "STAND_DEFAULT" and
                       self.samples["mc"][0].action_info.status.value == 100,
                       6, "Did not return to standing after retreat")
        self.standing()
        self.wait_for_navigation_feedback()

    def run_timed(self, destination, duration, speed):
        """Send a fixed backward command, then zero for 1 s and release it.

        Odometry is not a completion condition for this open-loop segment.
        Official control feedback, cancellation and input ownership still apply.
        """
        self.preflight()
        self.standing()
        acquired = False
        try:
            self.registered = True
            self.input_action(McInputAction.INPUTACTION_ADD)
            self.input_action(McInputAction.INPUTACTION_ENABLE)
            self.active = True
            began = last_log = time.monotonic()
            self.node.log(f"Timed retreat command={-speed:.3f} m/s for {duration:.2f} s")
            while time.monotonic() - began < duration:
                if self.node.stopping or not rclpy.ok():
                    raise RuntimeError("Retreat interrupted")
                self.health()
                self.send(-speed)
                self.tick(destination)
                now = time.monotonic()
                owned = self.samples["mc"][0].input_source.name == self.source
                if not owned and (acquired or now - began > .4):
                    raise RuntimeError("Lost velocity input ownership")
                acquired = acquired or owned
                if now - last_log >= .25:
                    self.node.log(f"Timed retreat elapsed={now-began:.2f} s command={-speed:.3f}")
                    last_log = now
            self.send(0)
            self.node.log("Timed retreat command window complete; sending zero for 1 s")
        finally:
            # cleanup repeats zero for 1 s, then deletes only our input source.
            self.cleanup()
        self.node.switch_mode("STAND_DEFAULT")
        self.standing()
        self.wait_for_navigation_feedback()
        self.node.log("Timed retreat handoff complete; actual distance was not measured")

    def settle(self, destination, start, leg_start, distance):
        deadline = time.monotonic() + 8
        anchor = None
        settled_since = None
        while time.monotonic() < deadline:
            self.send(0)
            self.tick(destination)
            current = self.pose()
            progress, lateral, turn = displacement(start, current)
            check_envelope(progress, lateral, turn, distance)
            leg = self.leg_position()
            if abs(math.hypot(leg[0]-leg_start[0], leg[1]-leg_start[1]) -
                   math.hypot(current[0]-start[0], current[1]-start[1])) > .15:
                raise RuntimeError("Leg and SLAM odometry disagree after stop")
            position_ok = arrived(progress, lateral, turn, distance)
            good = position_ok and self.measured_speed() <= .03
            if not good:
                anchor = settled_since = None
                continue
            if anchor is None or math.hypot(current[0]-anchor[0], current[1]-anchor[1]) > .015:
                anchor, settled_since = current, time.monotonic()
            if time.monotonic() - settled_since >= 2:
                self.node.log(f"Retreat FINISHED: measured {progress:.3f} m, stationary for 2 s")
                return
        raise RuntimeError("Retreat final distance or stationary check failed; navigation blocked")

    def cleanup(self):
        if not self.registered:
            return
        saved = self.node.stopping
        try:
            end = time.monotonic() + 1
            while rclpy.ok() and time.monotonic() < end:
                self.send(0)
                rclpy.spin_once(self.node, timeout_sec=.02)
            self.active = False
            self.node.stopping = False
            self.input_action(McInputAction.INPUTACTION_DELETE)
            self.registered = False
        finally:
            self.node.stopping = saved
