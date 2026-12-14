"""
Real Hardware bringup for Team 17 AMR (ESP32 micro-ROS + ESP32-CAM).
Before running this, start micro-ROS agent in another terminal:
  ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    xacro_file = os.path.join(
        get_package_share_directory('amr_gazebo'), 'urdf', 'amr_robot.urdf.xacro')
    loc_launch = os.path.join(
        get_package_share_directory('amr_localization'), 'launch', 'localization.launch.py')
    enable_motion = LaunchConfiguration('enable_motion')
    enable_lane_switch = LaunchConfiguration('enable_lane_switch')

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('enable_motion', default_value='false'),
        DeclareLaunchArgument('enable_lane_switch', default_value='true'),

        # 1) Static TF tree from the exact same robot URDF
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace='hardware',
            output='screen',
            parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
            remappings=[
                ('robot_description', '/robot_description'),
                ('joint_states', '/joint_states'),
            ],
        ),

        # 2) EKF Localization + State Estimator
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(loc_launch),
            launch_arguments={'use_sim_time': 'false'}.items(),
        ),
        Node(
            package='estimation_control',
            executable='estimator_node',
            name='state_estimator_node',
            namespace='localization',
            output='screen',
        ),

        # 3) Perception + Motion Control
        Node(
            package='amr_perception',
            executable='lane_detector_node',
            namespace='perception',
            output='screen',
        ),
        Node(
            package='amr_perception',
            executable='obstacle_detector_node',
            namespace='perception',
            output='screen',
            parameters=[{'obstacle_threshold': 1.2}],
        ),
        Node(
            package='estimation_control',
            executable='controller_node',
            name='motion_controller_node',
            namespace='control',
            output='screen',
            parameters=[{
                'enable_motion': enable_motion,
                'enable_lane_switch': enable_lane_switch,
            }],
            remappings=[
                ('/obstacle_detected', '/obstacle/detected'),
                ('/lane_offset', '/lane_offset'),
                ('/estimated_state', '/estimated_state'),
                ('/cmd_vel', '/cmd_vel'),
            ],
        ),
    ])
