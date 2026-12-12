"""
Integration test: Nav2 starts and every lifecycle node reaches "active".

No simulator: the saved map is loaded by map_server, and static transforms
stand in for the robot (map -> odom -> base_footprint). That is enough for
the costmaps, planner, controller, behaviours and BT navigator (including the
custom IsObstacleTooClose plugin and behaviour tree) to configure and
activate. The test then asks each node for its lifecycle state.
"""
import time
import unittest

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
import pytest
import rclpy

NAV2_NODES = ['map_server', 'amcl', 'controller_server', 'planner_server',
              'behavior_server', 'velocity_smoother', 'collision_monitor',
              'bt_navigator']
ACTIVATION_TIMEOUT_S = 90.0


def static_tf(parent, child):
    return Node(package='tf2_ros', executable='static_transform_publisher',
                name=f'static_tf_{parent}_to_{child}',
                arguments=['--frame-id', parent, '--child-frame-id', child])


@pytest.mark.launch_test
def generate_test_description():
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('navigation'), 'launch', 'navigation.launch.py'])),
        launch_arguments={'slam': 'false', 'use_sim_time': 'false'}.items())

    return LaunchDescription([
        static_tf('map', 'odom'),
        static_tf('odom', 'base_footprint'),
        navigation,
        launch_testing.actions.ReadyToTest(),
    ])


class TestNav2Lifecycle(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('nav2_lifecycle_probe')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def get_state(self, node_name, deadline):
        """Return the lifecycle state id of node_name, or None if unreachable."""
        client = self.node.create_client(GetState, f'/{node_name}/get_state')
        try:
            while not client.wait_for_service(timeout_sec=1.0):
                if time.monotonic() > deadline:
                    return None
            future = client.call_async(GetState.Request())
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
            return future.result().current_state.id if future.result() else None
        finally:
            self.node.destroy_client(client)

    def test_all_nav2_nodes_become_active(self):
        deadline = time.monotonic() + ACTIVATION_TIMEOUT_S
        states = {}
        for name in NAV2_NODES:
            # Lifecycle managers activate nodes one by one, so poll each node
            # until it is active or the shared deadline passes.
            while True:
                states[name] = self.get_state(name, deadline)
                if states[name] == State.PRIMARY_STATE_ACTIVE or time.monotonic() > deadline:
                    break
                time.sleep(0.5)
        self.assertEqual(
            states, {name: State.PRIMARY_STATE_ACTIVE for name in NAV2_NODES},
            'state id 3 = active; None = node not reachable')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_processes_exit_cleanly(self, proc_info):
        # 0 = clean exit; -2 / -15 = stopped by SIGINT / SIGTERM at shutdown.
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
