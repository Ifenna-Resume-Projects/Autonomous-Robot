"""
Nav2 for the obstacle-course robot.

- slam:=false (default): localise on the saved map with map_server + AMCL
- slam:=true: build the map live with slam_toolbox (slam.launch.py)

Then the navigation servers (planner, controller, behaviours, velocity smoother,
collision monitor, BT navigator) are started and brought to "active" by a lifecycle manager.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# Nodes each lifecycle manager starts, in this order
LOCALIZATION_NODES = ['map_server', 'amcl']
NAVIGATION_NODES = ['controller_server', 'planner_server', 'behavior_server',
                    'velocity_smoother', 'collision_monitor', 'bt_navigator']
# Everything that drives the robot publishes here; only the collision monitor
# publishes the real /cmd_vel.
TO_SMOOTHER = [('cmd_vel', 'cmd_vel_nav')]


def generate_launch_description():
    navigation = FindPackageShare('navigation')
    slam = LaunchConfiguration('slam')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')

    common = {'use_sim_time': use_sim_time}

    def nav2_node(package, executable, name=None, extra_params=None, remappings=None):
        return Node(package=package, executable=executable, name=name or executable,
                    output='screen', remappings=remappings or [],
                    parameters=[params_file, common] + ([extra_params] if extra_params else []))

    # --- Localisation: saved map + AMCL ---
    localization = GroupAction(
        condition=UnlessCondition(slam),
        actions=[
            nav2_node('nav2_map_server', 'map_server',
                      extra_params={'yaml_filename': map_yaml}),
            nav2_node('nav2_amcl', 'amcl'),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_localization', output='screen',
                 parameters=[common, {'autostart': autostart,
                                      'node_names': LOCALIZATION_NODES}]),
        ])

    # --- Or: live SLAM, which also provides map -> odom ---
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([navigation, 'launch', 'slam.launch.py'])),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(slam),
    )

    # --- Navigation servers ---
    navigation_nodes = [
        nav2_node('nav2_controller', 'controller_server', remappings=TO_SMOOTHER),
        nav2_node('nav2_planner', 'planner_server'),
        nav2_node('nav2_behaviors', 'behavior_server', remappings=TO_SMOOTHER),
        # Safety layer: limit acceleration, then check the sensors for collisions
        nav2_node('nav2_velocity_smoother', 'velocity_smoother', remappings=TO_SMOOTHER),
        nav2_node('nav2_collision_monitor', 'collision_monitor'),
        nav2_node('nav2_bt_navigator', 'bt_navigator',
                  extra_params={'default_nav_to_pose_bt_xml': PathJoinSubstitution(
                      [navigation, 'behavior_trees', 'navigate_with_proximity_guard.xml'])}),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[common, {'autostart': autostart,
                                  'node_names': NAVIGATION_NODES}]),
    ]

    return LaunchDescription([
        DeclareLaunchArgument('slam', default_value='false',
                              description='true: map live with slam_toolbox; '
                                          'false: AMCL on the saved map'),
        DeclareLaunchArgument('map', default_value=PathJoinSubstitution(
            [navigation, 'maps', 'obstacle_course.yaml']),
            description='Map yaml used when slam:=false'),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution(
            [navigation, 'config', 'nav2_params.yaml']),
            description='Nav2 parameter file'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='Bring the Nav2 servers to active automatically'),
        localization,
        slam_launch,
        *navigation_nodes,
    ])
