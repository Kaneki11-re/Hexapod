"""Bring up hex_ik: FootTargets -> JointCommands -> JointTrajectory bridge.

Does NOT launch Gazebo, robot_state_publisher, or SLAM -- this package only
needs `robot_description` to be available on the topic (transient_local) from
whatever already published it (e.g. hex_gazebo's launch, or
robot_state_publisher run standalone) and the existing hex_trajectory_controller
to be up to actually move anything.
"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import os


def generate_launch_description():
    pkg_share = get_package_share_directory('hex_ik')
    default_params = os.path.join(pkg_share, 'config', 'ik_params.yaml')

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='Path to hex_ik parameters YAML (hex_ik_node + joint_commands_to_trajectory).',
    )
    # Default true: this package's normal use is alongside Gazebo, whose
    # controller_manager runs on sim time. If a node's use_sim_time doesn't
    # match the controller's clock domain, message headers land in the wrong
    # time domain relative to the controller (see joint_commands_to_trajectory.py's
    # comment on this exact failure mode). Pass use_sim_time:=false to run this
    # launch file standalone with no /clock publisher (e.g. the README's offline
    # test steps) -- with it left true and no /clock, node time stays at 0.
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use the /clock topic (Gazebo) instead of wall time.',
    )
    use_sim_time = LaunchConfiguration('use_sim_time')

    ik_node = Node(
        package='hex_ik',
        executable='hex_ik_node.py',
        name='hex_ik_node',
        output='screen',
        parameters=[LaunchConfiguration('params_file'), {'use_sim_time': use_sim_time}],
    )

    bridge_node = Node(
        package='hex_ik',
        executable='joint_commands_to_trajectory.py',
        name='joint_commands_to_trajectory',
        output='screen',
        parameters=[LaunchConfiguration('params_file'), {'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([params_file_arg, use_sim_time_arg, ik_node, bridge_node])
