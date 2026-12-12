from launch import LaunchDescription
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Find the installed "description" package folder
    package = FindPackageShare('description')

    # Build the paths to the robot file and the RViz settings
    xacro_file = PathJoinSubstitution([package, 'urdf', 'urdf.xacro'])
    rviz_file = PathJoinSubstitution([package, 'rviz', 'urdf_check.rviz'])

    # Run xacro and keep its output as one text string
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        # Publishes where every robot part is (the TF tree)
        Node(package='robot_state_publisher',
             executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        # Sliders window for turning the wheels by hand
        Node(package='joint_state_publisher_gui',
             executable='joint_state_publisher_gui'),
        # 3D viewer, opened with our saved settings
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', rviz_file]),
    ])
