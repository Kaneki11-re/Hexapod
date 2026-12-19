#!/usr/bin/env python3
"""hex_gait_node: /cmd_vel -> hex_msgs/FootTargets, at a fixed publish rate.

Only subscribes /cmd_vel (per twist_mux's arbitrated output -- teleop and,
later, Nav2 both go through twist_mux first; this node never sees
/cmd_vel_teleop or /cmd_vel_nav directly). Independent of hex_ik: only ever
emits Cartesian foot positions, never joint angles.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

from hex_msgs.msg import FootTarget, FootTargets

from hex_gait.gait_core import GaitEngine, GaitParams, LegNominal


class HexGaitNode(Node):

    def __init__(self):
        super().__init__('hex_gait_node')

        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('foot_targets_topic', 'foot_targets')
        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('gait_pattern', 'TRIPOD')

        self.declare_parameter('step_height', 0.02)
        self.declare_parameter('step_length', 0.03)
        self.declare_parameter('period_sec', 1.2)
        self.declare_parameter('stance_ratio', 0.5)
        self.declare_parameter('max_linear_velocity', 0.15)
        self.declare_parameter('max_angular_velocity', 0.8)
        self.declare_parameter('cmd_vel_deadband', 0.01)
        self.declare_parameter('cmd_vel_timeout_sec', 0.5)

        # Nominal (stand-pose) foot positions per leg, base_link frame.
        # Derived by running this package's own FK/stand-pose values through
        # hex_ik's forward() at the rest_pose.yaml `stand` joint angles --
        # see hex_description/config/rest_pose.yaml for the source angles.
        # Declared flat (leg1_x, leg1_y, leg1_z, leg2_x, ...) since ROS 2
        # parameters don't support arrays-of-arrays cleanly.
        for leg_id in range(1, 7):
            self.declare_parameter(f'nominal_foot_positions.leg{leg_id}', [0.0, 0.0, 0.0])

        params = GaitParams(
            step_height=self.get_parameter('step_height').value,
            step_length=self.get_parameter('step_length').value,
            period=self.get_parameter('period_sec').value,
            stance_ratio=self.get_parameter('stance_ratio').value,
            max_linear_velocity=self.get_parameter('max_linear_velocity').value,
            max_angular_velocity=self.get_parameter('max_angular_velocity').value,
            cmd_vel_deadband=self.get_parameter('cmd_vel_deadband').value,
            cmd_vel_timeout_sec=self.get_parameter('cmd_vel_timeout_sec').value,
        )

        nominals = {}
        for leg_id in range(1, 7):
            xyz = self.get_parameter(f'nominal_foot_positions.leg{leg_id}').value
            nominals[leg_id] = LegNominal(leg_id, tuple(xyz))

        pattern = self.get_parameter('gait_pattern').value
        self._engine = GaitEngine(nominals, params, pattern=pattern)

        self._vx = 0.0
        self._vy = 0.0
        self._wz = 0.0
        self._last_cmd_vel_time = None  # rclpy Time; None until first msg

        self._cmd_sub = self.create_subscription(
            Twist, self.get_parameter('cmd_vel_topic').value, self._on_cmd_vel, 10
        )
        self._pub = self.create_publisher(
            FootTargets, self.get_parameter('foot_targets_topic').value, 20
        )

        rate = float(self.get_parameter('publish_rate_hz').value)
        self._timer = self.create_timer(1.0 / rate, self._on_timer)
        self.get_logger().info(
            f'hex_gait_node up: pattern={pattern}, publishing at {rate:.1f} Hz'
        )

    def _on_cmd_vel(self, msg: Twist):
        self._vx = msg.linear.x
        self._vy = msg.linear.y
        self._wz = msg.angular.z
        self._last_cmd_vel_time = self.get_clock().now()

    def _on_timer(self):
        now = self.get_clock().now()
        if self._last_cmd_vel_time is None:
            age = float('inf')
        else:
            age = (now - self._last_cmd_vel_time).nanoseconds * 1e-9

        t_sec = now.nanoseconds * 1e-9
        targets = self._engine.update(t_sec, self._vx, self._vy, self._wz, age)

        msg = FootTargets()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'base_link'
        for leg_id, (x, y, z) in targets.items():
            ft = FootTarget()
            ft.leg_id = leg_id
            ft.position.x = x
            ft.position.y = y
            ft.position.z = z
            msg.targets.append(ft)
        self._pub.publish(msg)


def main():
    rclpy.init()
    node = HexGaitNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
