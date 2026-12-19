"""Bring up twist_mux only. cmd_vel_out is remapped to /cmd_vel, matching
the pipeline: keyboard -> /cmd_vel_teleop -> twist_mux -> /cmd_vel ->
hex_gait (subscribes /cmd_vel only).

keyboard_teleop.py is deliberately NOT launched here (or from
locomotion.launch.py). `ros2 launch`'s ExecuteProcess does not forward the
parent terminal's stdin to child processes (see ros2/launch#735 and every
major ROS teleop package's own docs -- turtlebot, kobuki, robotino, etc. all
run their keyboard teleop node via a plain `ros2 run` in its own terminal,
never bundled into a shared launch file, for exactly this reason). Bundling
it here would make its raw-terminal key reads silently receive nothing,
regardless of what's typed in the launch's terminal window. Run it yourself,
in its own terminal, alongside this launch:

    ros2 run hex_teleop keyboard_teleop.py --ros-args \
      -p cmd_vel_topic:=/cmd_vel_teleop -p use_sim_time:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('hex_teleop')
    default_topics = os.path.join(pkg_share, 'config', 'twist_mux.yaml')
    default_locks = os.path.join(pkg_share, 'config', 'twist_mux_locks.yaml')

    topics_arg = DeclareLaunchArgument(
        'twist_mux_topics_file', default_value=default_topics,
        description='twist_mux topics/priorities/timeouts config.',
    )
    locks_arg = DeclareLaunchArgument(
        'twist_mux_locks_file', default_value=default_locks,
        description='twist_mux locks config.',
    )
    # See hex_ik/launch/ik.launch.py for the failure mode this guards against.
    # geometry_msgs/Twist has no header/stamp, so this doesn't affect
    # /cmd_vel_teleop or /cmd_vel content -- kept for consistency with the
    # rest of the chain and so any future stamped topic here is correct by
    # default. Was previously hardcoded to False on twist_mux; now matches
    # the same true-by-default / overridable-for-standalone-testing pattern
    # as hex_gait and hex_ik.
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use the /clock topic (Gazebo) instead of wall time.',
    )
    use_sim_time = LaunchConfiguration('use_sim_time')

    twist_mux_node = Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        output='screen',
        parameters=[
            LaunchConfiguration('twist_mux_topics_file'),
            {'use_sim_time': use_sim_time},
            LaunchConfiguration('twist_mux_locks_file'),
        ],
        remappings=[('cmd_vel_out', '/cmd_vel')],
    )

    return LaunchDescription([
        topics_arg, locks_arg, use_sim_time_arg, twist_mux_node,
    ])
