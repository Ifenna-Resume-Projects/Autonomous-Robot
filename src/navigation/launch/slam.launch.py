"""
Online asynchronous SLAM with slam_toolbox.

slam_toolbox is a lifecycle node: it starts "unconfigured" and must be
configured, then activated, before it publishes /map and map -> odom.
A Nav2 lifecycle_manager does that here (the same way Nav2 starts its own
servers) and keeps a "bond" with the node so a crash is noticed.

Why not launch events (EmitEvent + OnStateTransition, as slam_toolbox's own
launch file does)? That relies on launch catching the node's transition event.
When the whole system starts at once the event can be missed, leaving
slam_toolbox stuck in "inactive" (seen in testing), and Nav2 then waits
forever for map -> odom.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    slam_params_file = LaunchConfiguration('slam_params_file')

    default_params = PathJoinSubstitution(
        [FindPackageShare('navigation'), 'config', 'mapper_params_online_async.yaml'])

    slam_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[slam_params_file,
                    {'use_sim_time': use_sim_time,
                     'use_lifecycle_manager': True}],  # accept the manager's bond
        output='screen',
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_slam',
        parameters=[{'use_sim_time': use_sim_time,
                     'autostart': True,
                     'node_names': ['slam_toolbox']}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Follow the simulator clock on /clock'),
        DeclareLaunchArgument('slam_params_file', default_value=default_params,
                              description='slam_toolbox parameter file'),
        slam_node,
        lifecycle_manager,
    ])
