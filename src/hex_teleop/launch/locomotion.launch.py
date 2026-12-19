"""Full locomotion chain minus simulation AND minus the keyboard: twist_mux
-> /cmd_vel -> hex_gait -> foot_targets -> hex_ik -> joint_commands ->
JointTrajectory.

Deliberately does NOT launch Gazebo, robot_state_publisher, or SLAM (out of
scope for hex_gait/hex_ik per requirement) -- run hex_gazebo's own launch
alongside this one (it already provides robot_description and spawns
hex_trajectory_controller) to see the robot actually move.

Also deliberately does NOT launch keyboard_teleop.py (see
hex_teleop/launch/teleop.launch.py's docstring for why: ros2 launch does not
forward this terminal's stdin to it). Run it yourself, in its own terminal:

    ros2 run hex_teleop keyboard_teleop.py --ros-args \
      -p cmd_vel_topic:=/cmd_vel_teleop -p use_sim_time:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Forwarded to all three sub-launches so every node in the chain shares
    # one clock domain. Default true (this launch's main purpose is driving
    # Gazebo); pass false only if running against a robot_description/
    # controller stack that isn't on sim time.
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use the /clock topic (Gazebo) instead of wall time, for every node in the chain.',
    )
    use_sim_time = LaunchConfiguration('use_sim_time')

    teleop = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('hex_teleop'), 'launch', 'teleop.launch.py']
            )
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )
    gait = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('hex_gait'), 'launch', 'gait.launch.py']
            )
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )
    ik = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('hex_ik'), 'launch', 'ik.launch.py']
            )
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )
    return LaunchDescription([use_sim_time_arg, teleop, gait, ik])
