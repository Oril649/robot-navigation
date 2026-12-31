"""Starts all four nodes and checks that the robot really arrives at the goal."""
import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


def generate_test_description():
    launch_file = os.path.join(
        get_package_share_directory('robot_nav_ros'), 'launch', 'navigation.launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(launch_file),
                                 launch_arguments={'seed': '12'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestNavigation(unittest.TestCase):

    def test_robot_reaches_the_goal(self):
        rclpy.init()
        node = rclpy.create_node('navigation_test')
        results = []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, 'result', lambda msg: results.append(msg.data), latched)
        try:
            deadline = time.monotonic() + 240.0
            while not results and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.5)
        finally:
            node.destroy_node()
            rclpy.shutdown()
        self.assertEqual(results, ['reached'])
