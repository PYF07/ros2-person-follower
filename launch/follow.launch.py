"""Start the follower. Run this after the simulation is up."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('person_follower'), 'config', 'params.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('run_time', default_value='120.0',
                              description='Seconds to follow, 0 = until Ctrl+C'),
        Node(
            package='person_follower',
            executable='follower_node',
            parameters=[params, {
                'use_sim_time': True,
                'run_time': ParameterValue(LaunchConfiguration('run_time'), value_type=float),
            }],
            output='screen',
        ),
    ])
