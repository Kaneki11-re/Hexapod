#!/usr/bin/env python3
"""hex_ik_node: hex_msgs/FootTargets -> hex_msgs/JointCommands.

Geometry (hip mount xyz/yaw, J2/J3 offsets+axes, joint limits) is parsed at
runtime from the `robot_description` topic (published transient_local by
robot_state_publisher), NOT hardcoded -- the single source of truth stays
hex_description/urdf/mechanical_params.xacro. The one value mechanical_params.xacro
itself documents as unparseable from robot_description -- the foot/toe-tip
offset in the tibia link frame -- is exposed as the `tibia_foot_xyz` ROS
parameter, defaulting to the value currently in mechanical_params.xacro
(tibia_foot_xyz property), with that provenance noted below.

Never publishes NaN or an out-of-limit angle: if IK fails for a leg (target
unreachable / no valid branch within joint limits), that leg is dropped from
the outgoing JointCommands for this tick (the last good command stays live
on the controller side) and a throttled warning is logged.
"""
import math
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy

from std_msgs.msg import String
from hex_msgs.msg import FootTargets, JointCommand, JointCommands

from hex_ik.leg_geometry import JointLimits, LegGeometry, LegIK

NUM_LEGS = 6


def _parse_xyz(s: str):
    return tuple(float(v) for v in s.split())


def _parse_rpy_yaw(s: str) -> float:
    return float(s.split()[2])


class HexIkNode(Node):

    def __init__(self):
        super().__init__('hex_ik_node')

        # Default matches hex_description/urdf/mechanical_params.xacro
        # `tibia_foot_xyz` property exactly, at the time this package was
        # written -- re-run against the xacro if that value ever changes.
        self.declare_parameter('tibia_foot_xyz', [-0.0467, 0.0003, -0.1447])
        self.declare_parameter('fk_tolerance_m', 1e-4)
        self.declare_parameter('foot_targets_topic', 'foot_targets')
        self.declare_parameter('joint_commands_topic', 'joint_commands')

        self._foot_xyz = tuple(
            self.get_parameter('tibia_foot_xyz').get_parameter_value().double_array_value
        )
        self._fk_tol = self.get_parameter('fk_tolerance_m').value

        self._legs = {}  # leg_id -> LegIK
        self._last_cmd = {}  # leg_id -> (coxa, femur, tibia), last valid solve

        qos = QoSProfile(depth=1)
        qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        qos.reliability = QoSReliabilityPolicy.RELIABLE
        self._urdf_sub = self.create_subscription(
            String, 'robot_description', self._on_robot_description, qos
        )

        self._targets_sub = None  # created once geometry is parsed
        self._pub = self.create_publisher(
            JointCommands, self.get_parameter('joint_commands_topic').value, 10
        )

        self.get_logger().info('hex_ik_node waiting for robot_description...')

    # ------------------------------------------------------------------
    def _on_robot_description(self, msg: String):
        if self._legs:
            return  # already parsed; geometry is static for this node's lifetime
        try:
            self._legs = self._parse_urdf(msg.data)
        except Exception as exc:  # noqa: BLE001 - report and keep waiting
            self.get_logger().error(f'failed to parse robot_description: {exc}')
            return

        missing = [i for i in range(1, NUM_LEGS + 1) if i not in self._legs]
        if missing:
            self.get_logger().error(
                f'robot_description is missing leg joints for legs {missing}; '
                'hex_ik_node requires leg{1..6}_{coxa,femur,tibia}_joint'
            )
            self._legs = {}
            return

        self.get_logger().info(f'parsed geometry for {len(self._legs)} legs, ready.')
        self._targets_sub = self.create_subscription(
            FootTargets,
            self.get_parameter('foot_targets_topic').value,
            self._on_foot_targets,
            20,
        )

    def _parse_urdf(self, urdf_xml: str):
        root = ET.fromstring(urdf_xml)
        joints = {j.get('name'): j for j in root.findall('joint')}
        legs = {}
        for leg_id in range(1, NUM_LEGS + 1):
            coxa = joints.get(f'leg{leg_id}_coxa_joint')
            femur = joints.get(f'leg{leg_id}_femur_joint')
            tibia = joints.get(f'leg{leg_id}_tibia_joint')
            if coxa is None or femur is None or tibia is None:
                continue

            coxa_axis = _parse_xyz(coxa.find('axis').get('xyz'))
            femur_axis = _parse_xyz(femur.find('axis').get('xyz'))
            tibia_axis = _parse_xyz(tibia.find('axis').get('xyz'))
            self._assert_standard_axes(leg_id, coxa_axis, femur_axis, tibia_axis)

            coxa_origin = coxa.find('origin')
            femur_origin = femur.find('origin')
            tibia_origin = tibia.find('origin')

            hip_xyz = _parse_xyz(coxa_origin.get('xyz'))
            hip_yaw = _parse_rpy_yaw(coxa_origin.get('rpy', '0 0 0'))
            j2_xyz = _parse_xyz(femur_origin.get('xyz'))
            j3_xyz = _parse_xyz(tibia_origin.get('xyz'))
            j3_yaw = _parse_rpy_yaw(tibia_origin.get('rpy', '0 0 0'))

            coxa_limit = coxa.find('limit')
            femur_limit = femur.find('limit')
            tibia_limit = tibia.find('limit')

            geom = LegGeometry(
                leg_id=leg_id,
                hip_xyz=hip_xyz,
                hip_yaw=hip_yaw,
                j2_xyz=j2_xyz,
                j3_xyz=j3_xyz,
                j3_yaw=j3_yaw,
                foot_xyz=self._foot_xyz,
                coxa_limits=JointLimits(
                    float(coxa_limit.get('lower')), float(coxa_limit.get('upper'))
                ),
                femur_limits=JointLimits(
                    float(femur_limit.get('lower')), float(femur_limit.get('upper'))
                ),
                tibia_limits=JointLimits(
                    float(tibia_limit.get('lower')), float(tibia_limit.get('upper'))
                ),
            )
            legs[leg_id] = LegIK(geom)
        return legs

    @staticmethod
    def _assert_standard_axes(leg_id, coxa_axis, femur_axis, tibia_axis):
        """The closed-form IK in leg_geometry.py assumes coxa rotates about
        (an axis parallel to) Z and femur/tibia about (an axis parallel to)
        Y -- the standard hexapod coxa-yaw/femur-pitch/tibia-pitch layout
        documented as the design assumption in mechanical_params.xacro. Fail
        loudly instead of silently producing wrong angles if that ever
        changes."""

        def is_axis(v, idx):
            return abs(abs(v[idx]) - 1.0) < 1e-6 and all(
                abs(v[i]) < 1e-6 for i in range(3) if i != idx
            )

        if not is_axis(coxa_axis, 2):
            raise ValueError(f'leg{leg_id} coxa axis {coxa_axis} is not +-Z')
        if not is_axis(femur_axis, 1):
            raise ValueError(f'leg{leg_id} femur axis {femur_axis} is not +-Y')
        if not is_axis(tibia_axis, 1):
            raise ValueError(f'leg{leg_id} tibia axis {tibia_axis} is not +-Y')

    # ------------------------------------------------------------------
    def _on_foot_targets(self, msg: FootTargets):
        out = JointCommands()
        out.header = msg.header
        if not out.header.stamp.sec and not out.header.stamp.nanosec:
            out.header.stamp = self.get_clock().now().to_msg()

        for target in msg.targets:
            leg_id = target.leg_id
            ik = self._legs.get(leg_id)
            if ik is None:
                self.get_logger().warn(f'foot target for unknown leg_id={leg_id}, ignored',
                                        throttle_duration_sec=5.0)
                continue

            p = (target.position.x, target.position.y, target.position.z)
            sol = ik.solve(p, fk_tol=self._fk_tol)
            if sol is None:
                self.get_logger().warn(
                    f'leg{leg_id}: no valid IK solution for target {p}, holding last command',
                    throttle_duration_sec=2.0,
                )
                continue

            coxa, femur, tibia = sol
            if any(math.isnan(a) or math.isinf(a) for a in sol):
                # defensive: should be unreachable given solve()'s own checks
                continue
            self._last_cmd[leg_id] = sol

            jc = JointCommand()
            jc.leg_id = leg_id
            jc.coxa = coxa
            jc.femur = femur
            jc.tibia = tibia
            out.joints.append(jc)

        if out.joints:
            self._pub.publish(out)


def main():
    rclpy.init()
    node = HexIkNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
