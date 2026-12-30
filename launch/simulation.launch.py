"""Start Gazebo with a walking person, the robot, the detector and RViz."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, launch_file, condition=None, **arguments):
    """Include a launch file from another package."""
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments=arguments.items(),
        condition=condition,
    )


def generate_launch_description():
    here = get_package_share_directory('person_follower')
    tb3_gazebo = get_package_share_directory('turtlebot3_gazebo')
    params = os.path.join(here, 'config', 'params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='Open the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Open RViz'),
        SetEnvironmentVariable('TURTLEBOT3_MODEL', 'waffle_pi'),
        AppendEnvironmentVariable('GAZEBO_MODEL_PATH', os.path.join(tb3_gazebo, 'models')),

        include('gazebo_ros', 'gzserver.launch.py',
                world=os.path.join(here, 'worlds', 'room.world')),
        include('gazebo_ros', 'gzclient.launch.py',
                condition=IfCondition(LaunchConfiguration('gui'))),
        include('turtlebot3_gazebo', 'robot_state_publisher.launch.py', use_sim_time='true'),

        # The robot starts with its back to the person, so it has to search.
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=['-entity', 'waffle_pi',
                       '-file', os.path.join(
                           here, 'models', 'waffle_pi_follower', 'model.sdf'),
                       '-x', '-3.0', '-y', '-3.2', '-z', '0.01', '-Y', '3.14'],
        ),
        Node(
            package='person_follower',
            executable='detector_node',
            parameters=[params, {'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(here, 'rviz', 'follower.rviz')],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
