#!/usr/bin/env python3
"""keyboard_teleop: keyboard -> /cmd_vel_teleop (Twist).

  W / S : forward / backward   (linear.x)
  A / D : strafe left / right  (linear.y)
  Q / E : rotate left / right  (angular.z)
  X     : stop (zero all)
  Ctrl-C: exit (publishes zero first)

Speeds are configurable via the `linear_speed` / `angular_speed` parameters.
Each keypress sets the corresponding velocity component outright (does not
latch/accumulate across presses); unrecognized keys are ignored and the
previous command keeps being published at `publish_rate_hz` so twist_mux's
per-topic timeout does not expire between keypresses.
"""
import select
import sys
import termios
import tty

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

KEY_BINDINGS = {
    'w': (1.0, 0.0, 0.0),
    's': (-1.0, 0.0, 0.0),
    'a': (0.0, 1.0, 0.0),
    'd': (0.0, -1.0, 0.0),
    'q': (0.0, 0.0, 1.0),
    'e': (0.0, 0.0, -1.0),
    'x': (0.0, 0.0, 0.0),
}

INSTRUCTIONS = """
hex_teleop keyboard control
----------------------------
  W/S : forward / backward
  A/D : strafe left / right
  Q/E : rotate left / right
  X   : stop
  Ctrl-C to quit (publishes zero)
"""


class KeyboardTeleop(Node):

    def __init__(self):
        super().__init__('keyboard_teleop')
        self.declare_parameter('linear_speed', 0.08)
        self.declare_parameter('angular_speed', 0.4)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel_teleop')
        self.declare_parameter('publish_rate_hz', 10.0)

        self._linear_speed = float(self.get_parameter('linear_speed').value)
        self._angular_speed = float(self.get_parameter('angular_speed').value)
        self._pub = self.create_publisher(
            Twist, self.get_parameter('cmd_vel_topic').value, 10
        )
        self._vx = 0.0
        self._vy = 0.0
        self._wz = 0.0

        rate = float(self.get_parameter('publish_rate_hz').value)
        self._timer = self.create_timer(1.0 / rate, self._publish)

    def apply_key(self, key: str) -> bool:
        """Returns False if the key should trigger shutdown, True otherwise."""
        binding = KEY_BINDINGS.get(key.lower())
        if binding is None:
            return True
        lx, ly, az = binding
        self._vx = lx * self._linear_speed
        self._vy = ly * self._linear_speed
        self._wz = az * self._angular_speed
        return True

    def zero(self):
        self._vx = 0.0
        self._vy = 0.0
        self._wz = 0.0
        self._publish()

    def _publish(self):
        msg = Twist()
        msg.linear.x = self._vx
        msg.linear.y = self._vy
        msg.angular.z = self._wz
        self._pub.publish(msg)


def _read_key(settings, timeout_sec: float = 0.1) -> str:
    tty.setraw(sys.stdin.fileno())
    ready, _, _ = select.select([sys.stdin], [], [], timeout_sec)
    key = sys.stdin.read(1) if ready else ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


def main():
    rclpy.init()
    node = KeyboardTeleop()
    print(INSTRUCTIONS)

    if not sys.stdin.isatty():
        node.get_logger().error('keyboard_teleop needs an interactive TTY on stdin.')
        node.destroy_node()
        rclpy.shutdown()
        return

    settings = termios.tcgetattr(sys.stdin)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            key = _read_key(settings)
            if key == '\x03':  # Ctrl-C
                break
            if key:
                node.apply_key(key)
    except KeyboardInterrupt:
        pass
    finally:
        node.zero()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
