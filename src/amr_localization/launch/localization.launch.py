"""Launches robot_localization ekf_node (LifecycleNode with autostart) fusing /wheel/odom + /imu/data."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode


def generate_launch_description():
    ekf_config = os.path.join(
        get_package_share_directory('amr_localization'), 'config', 'ekf.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        LifecycleNode(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            namespace='localization',
            output='screen',
            autostart=True,
            parameters=[ekf_config, {'use_sim_time': use_sim_time}],
            remappings=[('odometry/filtered', '/odometry/filtered')],
        ),
    ])
