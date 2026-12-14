"""
Full simulation bringup for Team 17 AMR:
  Gazebo + Bridge (no /tf) + EKF Localization + Perception + Control.

Usage:
  ros2 launch amr_bringup bringup_sim.launch.py task:=1
  ros2 launch amr_bringup bringup_sim.launch.py task:=2
  ros2 launch amr_bringup bringup_sim.launch.py task:=2 rviz:=false enable_motion:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim_launch = os.path.join(
        get_package_share_directory('amr_gazebo'), 'launch', 'sim.launch.py')
    loc_launch = os.path.join(
        get_package_share_directory('amr_localization'), 'launch', 'localization.launch.py')

    task = LaunchConfiguration('task')
    rviz = LaunchConfiguration('rviz')
    headless = LaunchConfiguration('headless')
    enable_motion = LaunchConfiguration('enable_motion')

    # Task 1 start: y = 1.50 | Task 2 right-lane start: y = -1.70
    spawn_y = PythonExpression(["'1.50' if '", task, "' == '1' else '-1.70'"])

    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='2', description='1 or 2'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('enable_motion', default_value='true',
                              description='true = let amr_control drive /cmd_vel'),

        # 1) Gazebo + robot + bridge (use_ekf:=true so EKF owns odom->base_footprint TF)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(sim_launch),
            launch_arguments={
                'x': '0.0',
                'y': spawn_y,
                'yaw': '0.0',
                'rviz': rviz,
                'headless': headless,
                'use_ekf': 'true',
            }.items(),
        ),

        # 2) EKF Localization (/wheel/odom + /imu/data -> /odometry/filtered + TF)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(loc_launch),
            launch_arguments={'use_sim_time': 'true'}.items(),
        ),

        # 3) Perception nodes
        Node(
            package='amr_perception',
            executable='lane_detector_node',
            namespace='perception',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
        Node(
            package='amr_perception',
            executable='obstacle_detector_node',
            namespace='perception',
            output='screen',
            parameters=[{'use_sim_time': True, 'obstacle_threshold': 1.00}],
        ),

        # 4) Control node
        Node(
            package='amr_control',
            executable='controller_node',
            namespace='control',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'task': ParameterValue(task, value_type=int),
                'enable_motion': ParameterValue(enable_motion, value_type=bool),
            }],
        ),
    ])
