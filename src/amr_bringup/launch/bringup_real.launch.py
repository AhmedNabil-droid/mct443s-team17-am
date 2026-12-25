"""
Real Hardware & Digital Twin bringup for Team 17 AMR (ESP32 micro-ROS + ESP32-CAM).

Before running this, start micro-ROS agent in Terminal 1:
  source ~/install/setup.bash
  ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888

Examples:
  # 1) Sensors & Digital Twin check (safe: robot will NOT move autonomously)
  ros2 launch amr_bringup bringup_real.launch.py

  # 2) With ESP32-CAM video stream + OpenCV lane detection debug
  ros2 launch amr_bringup bringup_real.launch.py cam_url:=http://192.168.4.1:81/stream

  # 3) Autonomous Task 1 or Task 2 on real hardware (start slow at 0.30 m/s)
  ros2 launch amr_bringup bringup_real.launch.py task:=1 cam_url:=http://192.168.4.1:81/stream enable_motion:=true
  ros2 launch amr_bringup bringup_real.launch.py task:=2 cam_url:=http://192.168.4.1:81/stream enable_motion:=true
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
    track_length = LaunchConfiguration('track_length')
    stop_on_lane_lost = LaunchConfiguration('stop_on_lane_lost')
    cam_url = LaunchConfiguration('cam_url')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    ticks_per_rev = LaunchConfiguration('ticks_per_rev')
    black_threshold = LaunchConfiguration('black_threshold')
    contrast_thresh = LaunchConfiguration('contrast_thresh')
    roi_top_ratio = LaunchConfiguration('roi_top_ratio')
    camera_height = LaunchConfiguration('camera_height')
    camera_pitch = LaunchConfiguration('camera_pitch')

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)
    has_cam_url = PythonExpression(["len('", cam_url, "'.strip()) > 0"])

    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='1', description='1 or 2'),
        DeclareLaunchArgument('enable_motion', default_value='false',
                              description='SAFETY: keep false until sensors & teleop are verified'),
        DeclareLaunchArgument('target_speed', default_value='0.25',
                              description='Cruise speed [m/s] (start slow on real hardware)'),
        DeclareLaunchArgument('track_length', default_value='0.0',
                              description='Finish-line distance [m] (0.0 = drive any track length and stop when black lines end)'),
        DeclareLaunchArgument('stop_on_lane_lost', default_value='true',
                              description='SAFETY: immediately stop if no black lane lines are visible'),
        DeclareLaunchArgument('cam_url', default_value='',
                              description='ESP32-CAM MJPEG stream URL (e.g. http://10.119.241.184:81/stream)'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Open Task 1 Start/Stop Control Window with live camera & telemetry'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Open RViz2 Digital Twin (keep false during real runs to save CPU)'),
        DeclareLaunchArgument('ticks_per_rev', default_value='1496.0',
                              description='Wheel encoder ticks per full wheel revolution'),
        DeclareLaunchArgument('black_threshold', default_value='145',
                              description='Max grayscale intensity [0..255] for black tape'),
        DeclareLaunchArgument('contrast_thresh', default_value='22',
                              description='Min local floor-minus-tape contrast [0..255]'),
        DeclareLaunchArgument('roi_top_ratio', default_value='0.55',
                              description='Top of floor ROI [0.0..0.8] (ignores horizon/people)'),
        DeclareLaunchArgument('camera_height', default_value='0.230',
                              description='Camera height above ground [m]'),
        DeclareLaunchArgument('camera_pitch', default_value='0.55',
                              description='Camera downward tilt angle [rad]'),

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

        # 2) ESP32-CAM HTTP MJPEG stream -> /camera/image_raw + /camera/camera_info
        Node(
            package='amr_perception',
            executable='esp32_cam_node',
            namespace='hardware',
            output='screen',
            parameters=[{'stream_url': cam_url}],
            condition=IfCondition(has_cam_url),
        ),

        # 2b) ESP32 /wheel/ticks -> /wheel/odom + /joint_states (for EKF & RViz wheels)
        Node(
            package='amr_localization',
            executable='wheel_odom_node.py',
            namespace='localization',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'ticks_per_rev': ParameterValue(ticks_per_rev, value_type=float),
            }],
        ),

        # 3) EKF Localization (fuses ESP32 /wheel/odom + /imu/data -> /odometry/filtered + TF)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(loc_launch),
            launch_arguments={'use_sim_time': 'false'}.items(),
        ),

        # 4) Perception (Adaptive Contrast + HoughLinesP for real shiny floors / any pitch!)
        Node(
            package='amr_perception',
            executable='lane_detector_node',
            namespace='perception',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'detection_mode': 'adaptive',
                'contrast_thresh': ParameterValue(contrast_thresh, value_type=int),
                'max_tape_gray': ParameterValue(black_threshold, value_type=int),
                'roi_top_ratio': ParameterValue(roi_top_ratio, value_type=float),
                'black_threshold': ParameterValue(black_threshold, value_type=int),
                'camera_height': ParameterValue(camera_height, value_type=float),
                'camera_pitch': ParameterValue(camera_pitch, value_type=float),
            }],
        ),
        Node(
            package='amr_perception',
            executable='obstacle_detector_node',
            namespace='perception',
            output='screen',
            parameters=[{'use_sim_time': False, 'obstacle_threshold': 1.00}],
        ),

        # 5) Motion Control (Real-hardware critically damped anti-zigzag tuning!)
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
                'track_length': ParameterValue(track_length, value_type=float),
                'stop_on_lane_lost': ParameterValue(stop_on_lane_lost, value_type=bool),
                'k_stanley': 0.70,
                'k_heading': 0.55,
                'k_yaw_rate': 0.28,
                'k_d_lat': 0.18,
                'ey_deadband': 0.012,
                'max_angular': 0.55,
                'max_omega_step': 0.10,
                'switch_speed': 0.22,
                'k_lat_switch': 1.4,
                'k_yaw_switch': 1.8,
                'max_switch_yaw': 0.60,
                'max_angular_switch': 0.85,
                'switch_timeout_sec': 4.0,
                'switch_cooldown_sec': 0.5,
            }],
        ),

        # 5b) Lightweight Control Window (START / STOP + live camera, ToF, IMU, telemetry)
        Node(
            package='amr_control',
            executable='task1_gui',
            namespace='control',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'task': ParameterValue(task, value_type=int),
                'target_speed': ParameterValue(target_speed, value_type=float),
                'track_length': ParameterValue(track_length, value_type=float),
            }],
            condition=IfCondition(gui),
        ),

        # 6) RViz2 Digital Twin (live EKF pose, ToF range, Lane Debug Camera)
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': False}],
            condition=IfCondition(rviz),
        ),
    ])
