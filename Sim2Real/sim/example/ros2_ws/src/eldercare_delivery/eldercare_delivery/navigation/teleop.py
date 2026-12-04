#!/usr/bin/env python3

"""Small, dependency-free WASD teleop for the Unity omnidirectional base.

The terminal protocol does not normally expose key-up events.  A key is
therefore considered released after ``key_timeout`` seconds without a repeat
event.  A zero Twist is always sent when the active key set becomes empty and
again while restoring the terminal during shutdown.
"""

import select
import signal
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


HELP = """
Unity /cmd_vel WASD teleop (keep this terminal focused)

  W / S : forward / backward       linear.x
  A / D : strafe left / right      linear.y
  Q / E : turn left / right        angular.z
  Space : stop immediately
  Esc   : stop and quit

Keys may be combined. Release is inferred when key-repeat input stops.
Do not run this node while an autonomous Nav2 goal is active.
"""


class WasdTeleop(Node):
    def __init__(self) -> None:
        super().__init__('wasd_teleop')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('linear_speed', 0.35)
        self.declare_parameter('strafe_speed', 0.25)
        self.declare_parameter('angular_speed', 0.8)
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('key_timeout', 0.30)

        topic = self.get_parameter('cmd_vel_topic').value
        self.linear_speed = float(self.get_parameter('linear_speed').value)
        self.strafe_speed = float(self.get_parameter('strafe_speed').value)
        self.angular_speed = float(self.get_parameter('angular_speed').value)
        self.publish_rate = max(1.0, float(self.get_parameter('publish_rate').value))
        self.key_timeout = max(0.05, float(self.get_parameter('key_timeout').value))
        self.publisher = self.create_publisher(Twist, topic, 10)
        self.last_seen = {}
        self.was_moving = False

        self.get_logger().info(
            f'Publishing teleop to {topic}: '
            f'x={self.linear_speed:.2f} m/s, '
            f'y={self.strafe_speed:.2f} m/s, '
            f'yaw={self.angular_speed:.2f} rad/s, '
            f'key timeout={self.key_timeout:.2f} s'
        )

    def accept_key(self, key: str, now: float) -> bool:
        """Record a key event. Return False when the user requested exit."""
        key = key.lower()
        if key in {'w', 's', 'a', 'd', 'q', 'e'}:
            self.last_seen[key] = now
        elif key == ' ':
            self.last_seen.clear()
            self.publish_stop()
            self.was_moving = False
        elif key in {'\x1b', '\x03'}:
            return False
        return True

    def publish_current(self, now: float) -> None:
        self.last_seen = {
            key: stamp for key, stamp in self.last_seen.items() if now - stamp <= self.key_timeout
        }
        active = self.last_seen.keys()
        message = Twist()
        message.linear.x = self.linear_speed * (int('w' in active) - int('s' in active))
        message.linear.y = self.strafe_speed * (int('a' in active) - int('d' in active))
        message.angular.z = self.angular_speed * (int('q' in active) - int('e' in active))

        moving = bool(self.last_seen)
        if moving:
            self.publisher.publish(message)
        elif self.was_moving:
            self.publish_stop()
        self.was_moving = moving

    def publish_stop(self) -> None:
        self.publisher.publish(Twist())


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WasdTeleop()
    terminal = None
    terminal_owned = False
    previous_settings = None
    keep_running = True

    def request_stop(_signum, _frame):
        nonlocal keep_running
        keep_running = False

    previous_sigterm = signal.signal(signal.SIGTERM, request_stop)
    try:
        # Opening /dev/tty also works when the node is an optional child of a
        # ros2 launch process. It avoids reading launch log pipes as keyboard
        # input.
        try:
            terminal = open('/dev/tty', 'r', encoding='utf-8', errors='ignore')
            terminal_owned = True
        except OSError:
            if not sys.stdin.isatty():
                raise
            terminal = sys.stdin
        previous_settings = termios.tcgetattr(terminal.fileno())
        tty.setcbreak(terminal.fileno())
        print(HELP, flush=True)

        period = 1.0 / node.publish_rate
        while keep_running and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            readable, _, _ = select.select([terminal], [], [], period)
            now = time.monotonic()
            if readable:
                key = terminal.read(1)
                if key == '':
                    break
                if not node.accept_key(key, now):
                    break
            node.publish_current(now)
    except (KeyboardInterrupt, EOFError):
        pass
    except OSError as error:
        node.get_logger().error(f'Cannot read controlling terminal: {error}')
    finally:
        # Repeat the stop so a transient transport loss is less likely to leave
        # the Unity subscriber with its previous command.
        for _ in range(3):
            node.publish_stop()
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(0.03)
        if terminal is not None and previous_settings is not None:
            termios.tcsetattr(terminal.fileno(), termios.TCSADRAIN, previous_settings)
        if terminal is not None and terminal_owned:
            terminal.close()
        signal.signal(signal.SIGTERM, previous_sigterm)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
