"""
Task 2 - Obstacle Avoidance with Lane Switching: spawns the robot at the START
line of the RIGHT lane (lane center y = -1.70 m, facing +X).
Obstacle 1: right lane at x = 4 m | Obstacle 2: left lane at x = 8 m.

Usage:  ros2 launch amr_gazebo sim_task2.launch.py
        ros2 launch amr_gazebo sim_task2.launch.py rviz:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    sim_launch = os.path.join(
        get_package_share_directory('amr_gazebo'), 'launch', 'sim.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(sim_launch),
            launch_arguments={
                'x': '0.0',
                'y': '-1.70',
                'yaw': '0.0',
                'rviz': LaunchConfiguration('rviz'),
                'headless': LaunchConfiguration('headless'),
            }.items(),
        ),
    ])
