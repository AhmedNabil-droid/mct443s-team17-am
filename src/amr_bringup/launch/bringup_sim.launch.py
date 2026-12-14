"""
Full simulation bringup for Team 17 AMR (used by task1.launch.py and task2.launch.py):
  1. Gazebo + robot + bridge (no /tf -> EKF owns odom->base_footprint)
  2. EKF Localization (/wheel/odom + /imu/data -> /odometry/filtered + TF)
  3. State Estimator (estimation_control/estimator_node_sim reading /odometry/filtered -> /estimated_state)
  4. Perception (lane_detector_node + obstacle_detector_node)
  5. Motion Control (estimation_control/controller_node reading /estimated_state, /lane_offset, /obstacle/detected -> /cmd_vel)

Usage:
  ros2 launch amr_bringup task1.launch.py
  ros2 launch amr_bringup task2.launch.py
  ros2 launch amr_bringup task2.launch.py enable_motion:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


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
    enable_lane_switch = PythonExpression(["False if '", task, "' == '1' else True"])

    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='2', description='1 or 2'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('enable_motion', default_value='false',
                              description='true = allow controller_node to publish /cmd_vel'),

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

        # 3) Teammate State Estimator (reads EKF /odometry/filtered -> /estimated_state)
        Node(
            package='estimation_control',
            executable='estimator_node_sim',
            name='state_estimator_sim_node',
            namespace='localization',
            output='screen',
            parameters=[{'use_sim_time': True}],
            remappings=[
                ('/odom', '/odometry/filtered'),
                ('/estimated_state', '/estimated_state'),
            ],
        ),

        # 4) Perception nodes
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
            parameters=[{'use_sim_time': True, 'obstacle_threshold': 1.2}],
        ),

        # 5) Teammate Motion Controller (Stanley + Task 1/2 mode)
        Node(
            package='estimation_control',
            executable='controller_node',
            name='motion_controller_node',
            namespace='control',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'enable_lane_switch': enable_lane_switch,
                'enable_motion': enable_motion,
            }],
            remappings=[
                ('/obstacle_detected', '/obstacle/detected'),
                ('/lane_offset', '/lane_offset'),
                ('/estimated_state', '/estimated_state'),
                ('/cmd_vel', '/cmd_vel'),
            ],
        ),
    ])
