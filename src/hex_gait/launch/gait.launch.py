"""Bring up hex_gait_node alone. Does not launch Gazebo/SLAM/IK."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('hex_gait')
    default_params = os.path.join(pkg_share, 'config', 'gait_params.yaml')

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='Path to hex_gait_node parameters YAML.',
    )
    # See hex_ik/launch/ik.launch.py for why this matters: the gait phase
    # clock (self.get_clock().now() in hex_gait_node's timer) must run on the
    # same clock as the controller it ultimately drives, or downstream
    # trajectories land in the wrong time domain. Default true for the normal
    # (Gazebo) case; pass false for standalone/offline testing with no /clock.
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use the /clock topic (Gazebo) instead of wall time.',
    )

    gait_node = Node(
        package='hex_gait',
        executable='hex_gait_node.py',
        name='hex_gait_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )

    return LaunchDescription([params_file_arg, use_sim_time_arg, gait_node])
