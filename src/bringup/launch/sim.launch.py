from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, LaunchConfiguration,
                                  PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Find the installed folders of the packages we need files from
    bringup = FindPackageShare('bringup')
    description = FindPackageShare('description')
    navigation = FindPackageShare('navigation')

    # Build the paths to each file
    world_file = PathJoinSubstitution([bringup, 'worlds', 'obstacle_course.sdf'])
    bridge_file = PathJoinSubstitution([bringup, 'config', 'gz_bridge.yaml'])
    xacro_file = PathJoinSubstitution([description, 'urdf', 'urdf.xacro'])
    perception_file = PathJoinSubstitution(
        [FindPackageShare('perception'), 'config', 'perception_params.yaml'])
    ekf_file = PathJoinSubstitution([navigation, 'config', 'ekf.yaml'])

    # headless:=true runs Gazebo without a window (server only). The sensors
    # still render off-screen, so the LiDAR and camera keep working.
    headless = LaunchConfiguration('headless')
    headless_flags = PythonExpression(
        ["'-s --headless-rendering ' if '", headless, "' == 'true' else ''"])

    # Run xacro to turn the robot file into plain URDF text
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]), value_type=str)

    # 1. Start Gazebo with our world.
    #    "-r" means start running immediately instead of paused.
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'),
                                  'launch', 'gz_sim.launch.py'])),
        launch_arguments={'gz_args': ['-r ', headless_flags, world_file]}.items(),
    )

    # 2. Publish the robot's TF tree. use_sim_time makes it follow
    #    the simulator's clock, which arrives through the bridge.
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True}],
        output='screen',
    )

    # 3. Spawn the robot into Gazebo. It reads the description from the
    #    /robot_description topic. z = 0.05 drops it from just above the floor.
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description',
                   '-name', 'robot',
                   '-x', '0', '-y', '0', '-z', '0.05'],
        output='screen',
    )

    # 4. Run the bridge using the list of topics in gz_bridge.yaml
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_file,
                     'use_sim_time': True}],
        output='screen',
    )

    # 5. EKF: fuses /odom and /imu, publishes /odometry/filtered and is the
    #    only broadcaster of the odom -> base_footprint transform.
    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[ekf_file, {'use_sim_time': True}],
        output='screen',
    )

    # 6. Remove the LiDAR beams that hit the robot's own wheels:
    #    /scan_raw -> /scan. Started here so every user of the simulator
    #    (SLAM, Nav2, RViz) gets a clean /scan.
    scan_self_filter = Node(
        package='perception',
        executable='scan_self_filter_node',
        name='scan_self_filter',
        parameters=[perception_file, {'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo without its window'),
        gazebo,
        robot_state_publisher,
        spawn_robot,
        bridge,
        ekf,
        scan_self_filter,
    ])
