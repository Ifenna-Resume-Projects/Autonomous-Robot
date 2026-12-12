from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = PathJoinSubstitution(
        [FindPackageShare('perception'), 'config', 'perception_params.yaml'])

    # A container is an empty process that loads components (.so plugins).
    # "_mt" = multi-threaded executor: callbacks can run in parallel.
    container = ComposableNodeContainer(
        name='perception_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[
            ComposableNode(
                package='perception',
                plugin='perception::PointCloudFilterComponent',
                name='pointcloud_filter_component',
                parameters=[params_file, {'use_sim_time': use_sim_time}],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
        ],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Follow the simulator clock on /clock'),
        container,
    ])
