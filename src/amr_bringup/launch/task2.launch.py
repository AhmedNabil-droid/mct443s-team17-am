"""
Separate launch file for Task 2 (Two Lanes + Obstacle Avoidance, 80 cm x 10 m).

Usage:
  ros2 launch amr_bringup task2.launch.py
  ros2 launch amr_bringup task2.launch.py enable_motion:=true
  ros2 launch amr_bringup task2.launch.py rviz:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_sim = os.path.join(
        get_package_share_directory('amr_bringup'), 'launch', 'bringup_sim.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('enable_motion', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup_sim),
            launch_arguments={
                'task': '2',
                'rviz': LaunchConfiguration('rviz'),
                'headless': LaunchConfiguration('headless'),
                'enable_motion': LaunchConfiguration('enable_motion'),
            }.items(),
        ),
    ])
