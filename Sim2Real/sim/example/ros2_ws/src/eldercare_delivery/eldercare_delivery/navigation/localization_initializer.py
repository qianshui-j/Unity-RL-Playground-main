#!/usr/bin/env python3
"""Initialize the configured pre-existing Unity map through the AIMDK protocol."""

import json
import math
import signal
import threading
import time

from aimdk_msgs.srv import GetStoredMapByName
from geometry_msgs.msg import Pose
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String


class LocalizationInitializer(Node):
    def __init__(self):
        super().__init__('localization_initializer')
        self.declare_parameter('map_name', 'eldercare')
        self.declare_parameter('initial_pixel_u', 51.0)
        self.declare_parameter('initial_pixel_v', 26.0)
        self.declare_parameter('initial_yaw', 0.0)
        self.client = self.create_client(GetStoredMapByName, '/aimdk_5Fmsgs/srv/GetStoredMapByName')
        self.command = self.create_publisher(
            String,
            '/integrated_command',
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        self.pose = self.create_publisher(
            Pose,
            '/relocalization_pose',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.create_subscription(String, '/x2_sim/localization/state', self.receive_state, 10)
        self.state = {}
        self.received = 0.0
        self.session = None
        self.future = None
        self.requested_at = None
        self.pose_sent = False
        self.map_id = None
        self.before_epoch = None
        self.future_started_at = 0.0
        self.waiting_epoch = None
        self.waiting_since = None
        self.create_timer(0.1, self.tick)

    def receive_state(self, message):
        try:
            state = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if not isinstance(state, dict):
            return
        epoch = (state.get('session_id'), state.get('generation'))
        if state.get('state') == 'waiting_for_pose':
            if epoch != self.waiting_epoch:
                self.waiting_epoch = epoch
                self.waiting_since = time.monotonic()
        else:
            self.waiting_epoch = None
            self.waiting_since = None
        if state.get('state') == 'idle' and (
            self.state.get('state') != 'idle'
            or self.state.get('generation') != state.get('generation')
        ):
            self.future = None
            self.requested_at = None
            self.pose_sent = False
        self.state = state
        self.received = time.monotonic()

    def tick(self):
        now = time.monotonic()
        if not self.state or now - self.received > 1:
            return
        if self.state.get('session_id') != self.session:
            self.session = self.state.get('session_id')
            self.future = None
            self.requested_at = None
            self.pose_sent = False
            self.map_id = None
        if self.requested_at is not None:
            if self.state.get('state') == 'failed' or now - self.requested_at > 18:
                self.get_logger().error(
                    'Relocalization failed: ' + str(self.state.get('error', 'timeout'))
                )
                self.requested_at = None
                self.pose_sent = True
                return
            epoch = (self.state.get('session_id'), self.state.get('generation'))
            if (
                not self.pose_sent
                and self.waiting_since is not None
                and self.waiting_epoch == epoch
                and now - self.waiting_since >= 1.1
                and self.pose.get_subscription_count() > 0
                and self.state.get('state') == 'waiting_for_pose'
                and self.state.get('map_id') == self.map_id
                and epoch != self.before_epoch
            ):
                estimate = Pose()
                estimate.position.x = float(self.get_parameter('initial_pixel_u').value)
                estimate.position.y = float(self.get_parameter('initial_pixel_v').value)
                yaw = float(self.get_parameter('initial_yaw').value)
                if not all(
                    math.isfinite(v) for v in (estimate.position.x, estimate.position.y, yaw)
                ):
                    raise ValueError('Initial localization parameters must be finite')
                estimate.orientation.z = math.sin(yaw / 2)
                estimate.orientation.w = math.cos(yaw / 2)
                self.pose.publish(estimate)
                self.pose_sent = True
            if self.pose_sent and self.state.get('state') == 'located':
                self.get_logger().info(
                    f'Localized existing map {self.state.get("map_name")} id={self.map_id}'
                )
                self.requested_at = None
            return
        if self.state.get('state') == 'located':
            return
        # Reset re-arms initialization. A retained command after Player restart also needs a fresh pose.
        if self.state.get('state') not in ('idle', 'waiting_for_pose') or self.pose_sent:
            return
        if (
            self.state.get('state') == 'waiting_for_pose'
            and self.state.get('map_name') != self.get_parameter('map_name').value
        ):
            return
        if self.future is None:
            if self.client.service_is_ready():
                self.future = self.client.call_async(
                    GetStoredMapByName.Request(map_name=str(self.get_parameter('map_name').value))
                )
                self.future_started_at = now
            return
        if not self.future.done():
            if now - self.future_started_at > 10:
                self.future.cancel()
                self.future = None
                self.pose_sent = True
                self.get_logger().error('Map query timed out')
            return
        response = self.future.result()
        self.future = None
        if response.code != 0:
            self.pose_sent = True
            self.get_logger().error(f'Configured map is unavailable: code={response.code}')
            return
        if (
            self.state.get('state') == 'waiting_for_pose'
            and self.state.get('map_id') != response.map_id
        ):
            return
        self.map_id = response.map_id
        self.before_epoch = (self.state.get('session_id'), self.state.get('generation'))
        self.command.publish(String(data=f'start_relocalization:{self.map_id}'))
        self.requested_at = now


def main(args=None):
    stop = threading.Event()
    previous = {
        sig: signal.signal(sig, lambda *_: stop.set()) for sig in (signal.SIGINT, signal.SIGTERM)
    }
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = LocalizationInitializer()
    try:
        while not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for sig, handler in previous.items():
            signal.signal(sig, handler)


if __name__ == '__main__':
    main()
