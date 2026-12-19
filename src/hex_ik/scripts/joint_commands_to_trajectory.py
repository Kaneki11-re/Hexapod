#!/usr/bin/env python3
"""joint_commands_to_trajectory: hex_msgs/JointCommands -> trajectory_msgs/JointTrajectory.

Publishes to the EXISTING hex_trajectory_controller's topic command
interface (see hex_gazebo/config/controllers.yaml: hex_trajectory_controller
is a joint_trajectory_controller/JointTrajectoryController with
allow_partial_joints_goal: true, so a trajectory naming only a subset of the
18 joints is valid and leaves the rest of the controller's joints at their
last commanded position). Joint names are NOT renamed -- built exactly as
leg{id}_coxa_joint / leg{id}_femur_joint / leg{id}_tibia_joint, matching
hex_description/urdf/leg.xacro and hex_gazebo/config/controllers.yaml.
"""
import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from hex_msgs.msg import JointCommands


class JointCommandsToTrajectory(Node):

    def __init__(self):
        super().__init__('joint_commands_to_trajectory')

        self.declare_parameter('joint_commands_topic', 'joint_commands')
        self.declare_parameter('trajectory_topic', '/hex_trajectory_controller/joint_trajectory')
        # time_from_start for the single point in each published trajectory.
        # Kept short so successive gait ticks keep streaming new targets
        # rather than queueing a long trajectory; must stay >0 per
        # joint_trajectory_controller's own constraints.
        self.declare_parameter('point_time_from_start_sec', 0.1)

        self._dt = float(self.get_parameter('point_time_from_start_sec').value)

        self._sub = self.create_subscription(
            JointCommands,
            self.get_parameter('joint_commands_topic').value,
            self._on_joint_commands,
            20,
        )
        self._pub = self.create_publisher(
            JointTrajectory, self.get_parameter('trajectory_topic').value, 20
        )

    def _on_joint_commands(self, msg: JointCommands):
        if not msg.joints:
            return

        traj = JointTrajectory()
        # Deliberately NOT forwarding msg.header.stamp here. joint_trajectory_controller
        # treats a non-zero header.stamp as an ABSOLUTE start time in the controller's
        # own clock domain. hex_gait_node/hex_ik_node stamp their messages using this
        # process's ROS clock, which only matches the controller's (sim) clock when
        # every node in the chain has use_sim_time consistently set (see launch files).
        # If that ever drifts -- wrong launch args, a node started outside the intended
        # launch file, clang between wall and sim time -- a forwarded stamp can put the
        # start time far in the future in the controller's clock, so the trajectory is
        # silently queued and never executes: joints command/state topics all look fine,
        # nothing moves. A zero stamp means "start now" unconditionally, decoupling
        # motion from clock-domain correctness. frame_id is not meaningful to the
        # controller; left as the upstream value for traceability/debugging only.
        traj.header.stamp.sec = 0
        traj.header.stamp.nanosec = 0
        traj.header.frame_id = msg.header.frame_id
        point = JointTrajectoryPoint()

        sec = int(self._dt)
        nanosec = int((self._dt - sec) * 1e9)
        point.time_from_start = Duration(sec=sec, nanosec=nanosec)

        for jc in msg.joints:
            leg = jc.leg_id
            traj.joint_names.append(f'leg{leg}_coxa_joint')
            traj.joint_names.append(f'leg{leg}_femur_joint')
            traj.joint_names.append(f'leg{leg}_tibia_joint')
            point.positions.append(jc.coxa)
            point.positions.append(jc.femur)
            point.positions.append(jc.tibia)

        traj.points.append(point)
        self._pub.publish(traj)


def main():
    rclpy.init()
    node = JointCommandsToTrajectory()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
