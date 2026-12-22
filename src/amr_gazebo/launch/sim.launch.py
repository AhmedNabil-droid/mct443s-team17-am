"""
sim.launch.py - Main simulation launch file (used by sim_task1 / sim_task2).

Starts:
  1. Gazebo Harmonic with worlds/track.sdf
  2. robot_state_publisher  (reads the URDF, publishes /robot_description + TFs)
  3. ros_gz_sim create      (spawns the robot into Gazebo at x, y, yaw)
  4. ros_gz_bridge          (Gazebo <-> ROS 2 topics, see config/bridge.yaml)
  5. tof_scan_to_range      (/tof/scan -> /tof/range, like the real VL53L1X)
  6. RViz2                  (optional, rviz:=true)

Arguments: x, y, yaw, rviz (true/false), headless (true = no Gazebo GUI)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('amr_gazebo')
    world_file = os.path.join(pkg_share, 'worlds', 'track.sdf')
    xacro_file = os.path.join(pkg_share, 'urdf', 'amr_robot.urdf.xacro')
    bridge_config = os.path.join(pkg_share, 'config', 'bridge.yaml')
    bridge_no_tf_config = os.path.join(pkg_share, 'config', 'bridge_no_tf.yaml')
    rviz_config = os.path.join(pkg_share, 'rviz', 'amr_sim.rviz')
    gz_sim_launch = os.path.join(
        get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')

    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    yaw = LaunchConfiguration('yaw')
    rviz = LaunchConfiguration('rviz')
    headless = LaunchConfiguration('headless')
    use_ekf = LaunchConfiguration('use_ekf')
    software_gl = LaunchConfiguration('software_gl')

    declare_args = [
        DeclareLaunchArgument('x', default_value='0.0', description='Spawn X [m]'),
        DeclareLaunchArgument('y', default_value='1.50', description='Spawn Y [m]'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Spawn yaw [rad]'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz2'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true = run Gazebo server only (no GUI)'),
        DeclareLaunchArgument('use_ekf', default_value='false',
                              description='true = let EKF publish odom->base_footprint TF'),
        DeclareLaunchArgument('software_gl', default_value='true',
                              description='true = Mesa software GL (fixes VMware gpu_lidar depth bug)'),
    ]

    # 1) Gazebo (with GUI) -- '-r' starts the simulation immediately
    gazebo_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_sim_launch),
        launch_arguments={
            'gz_args': f'-r -v 2 {world_file} --render-engine ogre',
            'on_exit_shutdown': 'true',
        }.items(),
        condition=UnlessCondition(headless),
    )

    # 1b) Gazebo server only (no window) -- for quick tests
    gazebo_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_sim_launch),
        launch_arguments={
            'gz_args': f'-r -s -v 2 {world_file} --render-engine ogre',
            'on_exit_shutdown': 'true',
        }.items(),
        condition=IfCondition(headless),
    )

    # 2) robot_state_publisher: converts the Xacro into URDF and publishes the TF tree
    robot_urdf_cmd = Command(['xacro ', xacro_file])
    robot_description = ParameterValue(robot_urdf_cmd, value_type=str)
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace='sim',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        remappings=[
            ('robot_description', '/robot_description'),
            ('joint_states', '/joint_states'),
        ],
    )

    # 3) Spawn the robot into Gazebo directly from the Xacro string (no DDS wait)
    #    Delayed 3 s so Gazebo finishes loading amr_track_world first.
    spawn_robot = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                output='screen',
                arguments=['-world', 'amr_track_world', '-name', 'amr_robot',
                           '-string', robot_urdf_cmd,
                           '-x', x, '-y', y, '-z', '0.01', '-Y', yaw],
            )
        ],
    )

    # 4) Gazebo <-> ROS 2 bridge (skip /tf when EKF publishes odom->base_footprint)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        namespace='sim',
        output='screen',
        parameters=[{'config_file': bridge_config, 'use_sim_time': True}],
        condition=UnlessCondition(use_ekf),
    )

    bridge_no_tf = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        namespace='sim',
        output='screen',
        parameters=[{'config_file': bridge_no_tf_config, 'use_sim_time': True}],
        condition=IfCondition(use_ekf),
    )

    # 5) ToF converter (simulation only)
    tof_converter = Node(
        package='amr_gazebo',
        executable='tof_scan_to_range.py',
        namespace='sim',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    # 6) RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz),
    )

    # Ensure Gazebo Harmonic can resolve package://amr_gazebo/meshes/... URIs
    set_gz_resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.dirname(pkg_share),
    )

    set_software_gl = SetEnvironmentVariable(
        'LIBGL_ALWAYS_SOFTWARE', '1', condition=IfCondition(software_gl))

    return LaunchDescription(declare_args + [
        set_gz_resource_path,
        set_software_gl,
        gazebo_gui,
        gazebo_headless,
        robot_state_publisher,
        spawn_robot,
        bridge,
        bridge_no_tf,
        tof_converter,
        rviz_node,
    ])
