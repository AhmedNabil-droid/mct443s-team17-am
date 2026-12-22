"""
Real Hardware & Digital Twin bringup for Team 17 AMR (ESP32 + MPU6050 + ESP32-CAM).

Examples:
  # 1) Sensors & Digital Twin check (safe: robot will NOT move autonomously)
  ros2 launch amr_bringup bringup_real.launch.py cam_url:=http://<ESP32_CAM_IP>:81/stream

  # 2) Autonomous Task 1 on real hardware (start slow at 0.30 m/s)
  ros2 launch amr_bringup bringup_real.launch.py task:=1 cam_url:=http://<ESP32_CAM_IP>:81/stream enable_motion:=true

  # 3) Increase speed gradually once centered cleanly:
  ros2 launch amr_bringup bringup_real.launch.py task:=1 cam_url:=http://<ESP32_CAM_IP>:81/stream enable_motion:=true target_speed:=0.45
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gz_share = get_package_share_directory('amr_gazebo')
    xacro_file = os.path.join(gz_share, 'urdf', 'amr_robot.urdf.xacro')
    rviz_config = os.path.join(gz_share, 'rviz', 'amr_sim.rviz')
    loc_launch = os.path.join(
        get_package_share_directory('amr_localization'), 'launch', 'localization.launch.py')

    task = LaunchConfiguration('task')
    enable_motion = LaunchConfiguration('enable_motion')
    target_speed = LaunchConfiguration('target_speed')
    cam_url = LaunchConfiguration('cam_url')
    rviz = LaunchConfiguration('rviz')
    use_udp_bridge = LaunchConfiguration('use_udp_bridge')
    esp32_ip = LaunchConfiguration('esp32_ip')
    ticks_per_rev = LaunchConfiguration('ticks_per_rev')

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)
    has_cam_url = PythonExpression(["len('", cam_url, "'.strip()) > 0"])

    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='1', description='1 or 2'),
        DeclareLaunchArgument('enable_motion', default_value='false',
                              description='SAFETY: keep false until sensors & teleop are verified'),
        DeclareLaunchArgument('target_speed', default_value='0.30',
                              description='Cruise speed [m/s] (start slow on real hardware)'),
        DeclareLaunchArgument('cam_url', default_value='',
                              description='ESP32-CAM MJPEG stream URL (e.g. http://192.168.4.1:81/stream)'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Open RViz2 Digital Twin visualization'),
        DeclareLaunchArgument('use_udp_bridge', default_value='true',
                              description='true = connect to esp32_motor_driver.ino over UDP 4210'),
        DeclareLaunchArgument('esp32_ip', default_value='255.255.255.255',
                              description='ESP32 IP (255.255.255.255 = auto-discover on Wi-Fi)'),
        DeclareLaunchArgument('ticks_per_rev', default_value='1496.0',
                              description='Encoder ticks per wheel revolution'),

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

        # 2) ESP32 Base Hardware Bridge (/cmd_vel -> UDP 4210; UDP -> /wheel/odom, /imu/data, /joint_states)
        Node(
            package='amr_control',
            executable='esp32_base_node',
            namespace='hardware',
            output='screen',
            parameters=[{
                'esp32_ip': esp32_ip,
                'ticks_per_rev': ParameterValue(ticks_per_rev, value_type=float),
            }],
            condition=IfCondition(use_udp_bridge),
        ),

        # 3) ESP32-CAM HTTP MJPEG stream -> /camera/image_raw + /camera/camera_info
        Node(
            package='amr_perception',
            executable='esp32_cam_node',
            namespace='hardware',
            output='screen',
            parameters=[{'stream_url': cam_url}],
            condition=IfCondition(has_cam_url),
        ),

        # 4) EKF Localization (fuses ESP32 /wheel/odom + MPU6050 /imu/data -> /odometry/filtered + TF)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(loc_launch),
            launch_arguments={'use_sim_time': 'false'}.items(),
        ),

        # 5) Perception (same exact OpenCV + ToF nodes used in Gazebo!)
        Node(
            package='amr_perception',
            executable='lane_detector_node',
            namespace='perception',
            output='screen',
            parameters=[{'use_sim_time': False}],
        ),
        Node(
            package='amr_perception',
            executable='obstacle_detector_node',
            namespace='perception',
            output='screen',
            parameters=[{'use_sim_time': False, 'obstacle_threshold': 1.00}],
        ),

        # 6) Motion Control (same exact Stanley + IMU Damping + State Machine!)
        Node(
            package='amr_control',
            executable='controller_node',
            namespace='control',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'task': ParameterValue(task, value_type=int),
                'enable_motion': ParameterValue(enable_motion, value_type=bool),
                'target_speed': ParameterValue(target_speed, value_type=float),
            }],
        ),

        # 7) RViz2 Digital Twin (live EKF pose, ToF range, Lane Debug Camera)
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': False}],
            condition=IfCondition(rviz),
        ),
    ])
