#!/usr/bin/env python3
"""Keep Nav2 ready only for fresh Unity localization and the real base TF."""

import json
import signal
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from nav2_msgs.srv import ManageLifecycleNodes
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


def observations_ready(clock_received, clock_seconds, transform_seconds, now):
    return (
        clock_received is not None
        and now - clock_received <= 0.75
        and clock_seconds is not None
        and clock_seconds > 0
        and transform_seconds is not None
        and -0.1 <= clock_seconds - transform_seconds <= 0.75
    )


class NavigationStartupGate(Node):
    def __init__(self):
        super().__init__('navigation_startup_gate')
        self.declare_parameter('require_clock', True)
        self.declare_parameter('map_name', 'eldercare')
        self.clock_received = None
        self.clock_seconds = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(Clock, '/clock', self.receive_clock, 10)
        self.client = self.create_client(
            ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes'
        )
        self.future = None
        self.command = None
        self.active = False
        self.started = False
        self.state = {}
        self.state_received = 0.0
        self.epoch = None
        self.needs_reset = False
        self.create_subscription(String, '/x2_sim/localization/state', self.receive_state, 10)
        self.get_logger().info('Waiting for fresh localization and Unity map -> base_link TF')

    def receive_state(self, message):
        try:
            state = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if not isinstance(state, dict):
            return
        epoch = (state.get('session_id'), state.get('generation'))
        if epoch != self.epoch:
            if self.epoch is not None and self.started:
                self.needs_reset = True
            self.buffer.clear()
        self.epoch = epoch
        self.state = state
        self.state_received = time.monotonic()

    def receive_clock(self, message):
        self.clock_received = time.monotonic()
        self.clock_seconds = message.clock.sec + message.clock.nanosec / 1e9

    def tick(self):
        if self.future is not None:
            if self.future.done():
                if not self.future.result().success:
                    raise RuntimeError('Nav2 lifecycle transition failed')
                if self.command == ManageLifecycleNodes.Request.RESET:
                    self.started = self.active = False
                    self.needs_reset = False
                else:
                    self.active = self.command != ManageLifecycleNodes.Request.PAUSE
                    self.started |= self.active
                self.future = None
            return False
        now = time.monotonic()
        valid = (
            self.state.get('state') == 'located'
            and now - self.state_received < 1.0
            and self.state.get('map_name') == self.get_parameter('map_name').value
        )
        if self.needs_reset or self.active and not valid:
            if self.client.service_is_ready():
                self.command = (
                    ManageLifecycleNodes.Request.RESET
                    if self.needs_reset
                    else ManageLifecycleNodes.Request.PAUSE
                )
                self.future = self.client.call_async(
                    ManageLifecycleNodes.Request(command=self.command)
                )
            return False
        if not valid or self.active:
            return False
        try:
            transform = self.buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except TransformException:
            return False
        stamp = transform.header.stamp.sec + transform.header.stamp.nanosec / 1e9
        clock_received, clock_seconds = self.clock_received, self.clock_seconds
        if not self.get_parameter('require_clock').value:
            clock_received, clock_seconds = now, self.get_clock().now().nanoseconds / 1e9
        minimum = (
            self.state.get('located_stamp_sec', 0)
            + self.state.get('located_stamp_nanosec', 0) * 1e-9
        )
        if (
            stamp >= minimum
            and observations_ready(clock_received, clock_seconds, stamp, now)
            and self.client.service_is_ready()
        ):
            self.get_logger().info('Live clock and map TF received; activating Nav2')
            self.command = (
                ManageLifecycleNodes.Request.RESUME
                if self.started
                else ManageLifecycleNodes.Request.STARTUP
            )
            self.future = self.client.call_async(ManageLifecycleNodes.Request(command=self.command))
        return False


def main(args=None):
    stop = threading.Event()
    previous = {
        sig: signal.signal(sig, lambda *_: stop.set()) for sig in (signal.SIGINT, signal.SIGTERM)
    }
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = NavigationStartupGate()
    try:
        while not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
            node.tick()
    finally:
        node.listener.unregister()
        node.destroy_node()
        rclpy.shutdown()
        for sig, handler in previous.items():
            signal.signal(sig, handler)


if __name__ == '__main__':
    main()
