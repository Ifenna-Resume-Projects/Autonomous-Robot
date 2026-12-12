"""Patrol manager: sends the waypoints in patrol_waypoints.yaml to Nav2.

Start the robot first (ros2 launch bringup robot.launch.py), then:
  ros2 launch autonomy autonomy.launch.py
  ros2 launch autonomy autonomy.launch.py max_loops:=1   # one lap, then stop
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    waypoints_file = LaunchConfiguration('waypoints_file')
    max_loops = LaunchConfiguration('max_loops')

    return LaunchDescription([
        DeclareLaunchArgument('waypoints_file', default_value=PathJoinSubstitution(
            [FindPackageShare('autonomy'), 'config', 'patrol_waypoints.yaml'])),
        DeclareLaunchArgument('max_loops', default_value='0',
                              description='Laps before stopping (0 = forever)'),
        Node(
            package='autonomy',
            executable='mission_manager_node',
            name='mission_manager',
            parameters=[waypoints_file,
                        {'use_sim_time': True,
                         'max_loops': ParameterValue(max_loops, value_type=int)}],
            output='screen',
        ),
    ])
