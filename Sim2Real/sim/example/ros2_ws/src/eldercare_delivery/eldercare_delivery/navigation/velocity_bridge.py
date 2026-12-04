#!/usr/bin/env python3
"""Map Nav2 Twist to the same registered AimDK velocity interface in sim/real."""

import json
import math
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from aimdk_msgs.msg import CommonState, McInputAction, McLocomotionVelocity
from aimdk_msgs.srv import SetMcInputSource


class VelocityCommand:
    def __init__(self, timeout, limits, *, reverse_limit=None):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('command_timeout must be positive and finite')
        if len(limits) != 3 or not all(math.isfinite(x) and x > 0 for x in limits):
            raise ValueError('velocity limits must be positive and finite')
        self.reverse_limit = limits[0] if reverse_limit is None else reverse_limit
        if not math.isfinite(self.reverse_limit) or self.reverse_limit <= 0:
            raise ValueError('reverse velocity limit must be positive and finite')
        self.timeout, self.limits = timeout, limits
        self.lower_limits = (-self.reverse_limit, -limits[1], -limits[2])
        self.clear()

    def clear(self):
        self.values = (0.0, 0.0, 0.0)
        self.received = -math.inf

    def receive(self, msg, now):
        values = (msg.linear.x, msg.linear.y, msg.angular.z)
        if not all(math.isfinite(x) for x in values):
            self.clear()
            return False
        self.values = tuple(
            max(lower, min(upper, value))
            for value, lower, upper in zip(values, self.lower_limits, self.limits)
        )
        self.received = now
        return True

    def sample(self, now):
        return self.values if self.fresh(now) else (0.0,) * 3

    def fresh(self, now):
        return 0 <= now - self.received < self.timeout


def sample_velocity_commands(normal, precision, now):
    # A fresh precision stop must override the smoother's deceleration tail.
    return precision.sample(now) if precision.fresh(now) else normal.sample(now)


def registration_succeeded(response):
    return (
        response is not None
        and response.response.header.code == 0
        and response.response.state.value == CommonState.SUCCESS
    )


class AimdkVelocityBridge(Node):
    def __init__(self):
        super().__init__('aimdk_velocity_bridge')
        defaults = {
            'input_topic': '/cmd_vel',
            'precision_input_topic': '/eldercare/navigation/precision_cmd_vel',
            'output_topic': '/aima/mc/locomotion/velocity',
            'input_source_service': '/aimdk_5Fmsgs/srv/SetMcInputSource',
            'source': 'nav2',
            'priority': 40,
            'source_timeout_ms': 1000,
            'command_timeout': 0.5,
            'publish_frequency': 50.0,
            'max_forward': 1.2,
            'max_reverse': 1.0,
            'max_lateral': 1.0,
            'max_angular': 1.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        def parameter(name):
            return self.get_parameter(name).value

        self.source = str(parameter('source'))
        self.priority = int(parameter('priority'))
        self.source_timeout = int(parameter('source_timeout_ms'))
        frequency = float(parameter('publish_frequency'))
        if (
            not self.source
            or not 0 <= self.priority <= 100
            or self.source_timeout <= 0
            or not math.isfinite(frequency)
            or frequency <= 0
        ):
            raise ValueError('Invalid source registration or publish frequency')
        self.command = VelocityCommand(
            float(parameter('command_timeout')),
            tuple(float(parameter(name)) for name in ('max_forward', 'max_lateral', 'max_angular')),
            reverse_limit=float(parameter('max_reverse')),
        )
        self.precision_command = VelocityCommand(
            self.command.timeout, self.command.limits, reverse_limit=self.command.reverse_limit
        )
        self.publisher = self.create_publisher(
            McLocomotionVelocity, str(parameter('output_topic')), 1
        )
        self.client = self.create_client(SetMcInputSource, str(parameter('input_source_service')))
        self.create_subscription(Twist, str(parameter('input_topic')), self.receive, 1)
        self.create_subscription(
            Twist, str(parameter('precision_input_topic')), self.receive_precision, 1
        )
        self.registered = False
        self.registration_action = McInputAction.INPUTACTION_ADD
        self.future = None
        self.next_attempt = 0.0
        self.sequence = 0
        self.last_command_stamp = None
        self.last_ros_time = None
        self.last_clock_advance = time.monotonic()
        self.control_session_id = None
        self.create_subscription(String, '/x2_sim/control/state', self.receive_control, 10)
        self.status_publisher = self.create_publisher(
            String, '/aima/mc/locomotion/bridge_status', 10
        )
        self.create_timer(0.25, self.publish_status, clock=Clock(clock_type=ClockType.STEADY_TIME))
        # Wall time watchdog continues to run if Unity /clock pauses.
        self.timer = self.create_timer(
            1.0 / frequency, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )

    def receive(self, message):
        if self.registered:
            self.command.receive(message, time.monotonic())

    def receive_precision(self, message):
        if self.registered:
            self.precision_command.receive(message, time.monotonic())

    def clear_commands(self):
        self.command.clear()
        self.precision_command.clear()
        self.last_command_stamp = None

    def receive_control(self, message):
        try:
            state = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if not isinstance(state, dict):
            return
        session_id = state.get('session_id')
        if (
            not isinstance(session_id, str)
            or not session_id
            or session_id == self.control_session_id
        ):
            return
        self.control_session_id = session_id
        self.registered = False
        self.registration_action = McInputAction.INPUTACTION_ADD
        self.clear_commands()
        if self.future is not None:
            self.client.remove_pending_request(self.future)
            self.future.cancel()
            self.future = None
        self.next_attempt = 0.0

    def publish_status(self):
        self.status_publisher.publish(
            String(
                data=json.dumps(
                    {
                        'schema_version': 1,
                        'source': self.source,
                        'registered': self.registered,
                        'stamp_s': self.get_clock().now().nanoseconds * 1e-9,
                    }
                )
            )
        )

    def tick(self):
        now = time.monotonic()
        ros_now = self.get_clock().now().nanoseconds
        if self.last_ros_time is not None and ros_now < self.last_ros_time:
            self.clear_commands()
            self.registered = False
            self.registration_action = McInputAction.INPUTACTION_ADD
        if ros_now != self.last_ros_time:
            self.last_clock_advance = now
        self.last_ros_time = ros_now
        if not self.client.service_is_ready():
            self.registered = False
            self.clear_commands()
        if self.future is not None:
            if self.future.done():
                try:
                    self.registered = registration_succeeded(self.future.result())
                except Exception as error:
                    self.get_logger().warning(f'Input source registration failed: {error}')
                    self.registered = False
                self.future = None
                self.clear_commands()  # Require a fresh command after acquiring control.
                if self.registered:
                    self.get_logger().info(f'Registered AimDK source {self.source}')
                else:
                    # The previous ADD may have reached this Player before its
                    # reply was lost/cancelled, or before this node restarted.
                    self.registration_action = (
                        McInputAction.INPUTACTION_MODIFY
                        if self.registration_action == McInputAction.INPUTACTION_ADD
                        else McInputAction.INPUTACTION_ADD
                    )
            elif now >= self.next_attempt:
                self.client.remove_pending_request(self.future)
                self.future.cancel()
                self.future = None
        if (
            not self.registered
            and self.future is None
            and now >= self.next_attempt
            and self.client.service_is_ready()
        ):
            request = SetMcInputSource.Request()
            request.request.header.stamp = self.get_clock().now().to_msg()
            request.action.value = self.registration_action
            request.input_source.name = self.source
            request.input_source.priority = self.priority
            request.input_source.timeout = self.source_timeout
            self.future = self.client.call_async(request)
            self.next_attempt = now + 2.0
        if self.registered:
            values = sample_velocity_commands(self.command, self.precision_command, now)
            if now - self.last_clock_advance >= self.command.timeout:
                self.clear_commands()
                values = (0.0,) * 3
            self.publish(values)

    def publish(self, values):
        stamp = self.get_clock().now()
        # Several wall-timer ticks can share one Unity clock sample. Sending
        # different moving commands with that same stamp creates zero-time
        # acceleration steps at the actuator. Stops still publish immediately.
        previous = getattr(self, 'last_command_stamp', None)
        if any(values) and previous is not None and stamp.nanoseconds <= previous:
            return
        message = McLocomotionVelocity()
        message.header.stamp = stamp.to_msg()
        message.header.meas_stamp = message.header.stamp
        message.header.frame_id = 'base_link'
        message.header.sequence = self.sequence
        self.sequence = (self.sequence + 1) & 0xFFFFFFFF
        message.source = self.source
        (message.forward_velocity, message.lateral_velocity, message.angular_velocity) = values
        self.publisher.publish(message)
        self.last_command_stamp = stamp.nanoseconds


def main(args=None):
    rclpy.init(args=args)
    node = AimdkVelocityBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok() and node.registered:
            node.publish((0.0,) * 3)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
