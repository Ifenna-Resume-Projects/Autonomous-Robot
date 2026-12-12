"""
Whole system in one command: simulator + EKF, perception, Nav2, optional RViz.

How to run it:
- AMCL on the saved map:  ros2 launch bringup robot.launch.py
- map while navigating:   ros2 launch bringup robot.launch.py slam:=true
- no windows at all:      ros2 launch bringup robot.launch.py headless:=true rviz:=false
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def include(package, launch_file, arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package), 'launch', launch_file])),
        launch_arguments=arguments.items())


def generate_launch_description():
    headless = LaunchConfiguration('headless')
    slam = LaunchConfiguration('slam')
    rviz = LaunchConfiguration('rviz')

    rviz_config = PathJoinSubstitution(
        [FindPackageShare('bringup'), 'rviz', 'navigation.rviz'])

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo without its window'),
        DeclareLaunchArgument('slam', default_value='false',
                              description='true: slam_toolbox; false: AMCL on the saved map'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),

        # 1. Gazebo, robot_state_publisher, bridge, EKF
        include('bringup', 'sim.launch.py', {'headless': headless}),
        # 2. Depth-camera filter -> /camera/obstacles_filtered
        include('perception', 'perception.launch.py', {'use_sim_time': 'true'}),
        # 3. Localisation (AMCL or SLAM) + Nav2 servers
        include('navigation', 'navigation.launch.py', {'slam': slam, 'use_sim_time': 'true'}),
        # 4. RViz with maps, costmaps, sensors and the Nav2 goal tool
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
             parameters=[{'use_sim_time': True}], output='screen',
             condition=IfCondition(rviz)),
    ])
