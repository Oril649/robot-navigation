"""Starts the simulated robot and the three navigation nodes.

ros2 launch robot_nav_ros navigation.launch.py seed:=12 exit_when_done:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('robot_nav_ros'), 'config', 'params.yaml')
    seed = ParameterValue(LaunchConfiguration('seed'), value_type=int)
    exit_when_done = ParameterValue(LaunchConfiguration('exit_when_done'), value_type=bool)

    def node(name, *extra, **options):
        return Node(package='robot_nav_ros', executable=f'{name}_node', name=name,
                    output='screen', parameters=[params, *extra], **options)

    return LaunchDescription([
        DeclareLaunchArgument('seed', default_value='12', description='Which random room to use'),
        DeclareLaunchArgument('exit_when_done', default_value='false',
                              description='Stop everything after the result is known'),
        node('simulator', {'seed': seed, 'exit_when_done': exit_when_done}, on_exit=Shutdown()),
        node('slam'),
        node('planner'),
        node('controller'),
    ])
