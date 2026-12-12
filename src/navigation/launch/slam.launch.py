"""Online asynchronous SLAM with slam_toolbox.

slam_toolbox is a lifecycle node: it starts "unconfigured" and must be told to
configure, then activate. This file does that automatically:
  1. as soon as the node starts, emit a CONFIGURE transition;
  2. when it reaches "inactive" (configure finished), emit ACTIVATE.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, RegisterEventHandler
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.substitutions import FindPackageShare
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    slam_params_file = LaunchConfiguration('slam_params_file')

    default_params = PathJoinSubstitution(
        [FindPackageShare('navigation'), 'config', 'mapper_params_online_async.yaml'])

    slam_node = LifecycleNode(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        namespace='',
        parameters=[slam_params_file, {'use_sim_time': use_sim_time}],
        output='screen',
    )

    # Step 1: configure as soon as the process is up
    configure = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(slam_node),
        transition_id=Transition.TRANSITION_CONFIGURE))

    # Step 2: once configuring -> inactive has happened, activate
    activate = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slam_node,
        start_state='configuring',
        goal_state='inactive',
        entities=[
            LogInfo(msg='slam_toolbox configured, activating'),
            EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_action(slam_node),
                transition_id=Transition.TRANSITION_ACTIVATE)),
        ]))

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Follow the simulator clock on /clock'),
        DeclareLaunchArgument('slam_params_file', default_value=default_params,
                              description='slam_toolbox parameter file'),
        slam_node,
        configure,
        activate,
    ])
