from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='estimation_control',
            executable='estimator_node_sim',
            name='state_estimator_sim_node',
            output='screen'
        ),
        Node(
            package='estimation_control',
            executable='controller_node',
            name='motion_controller_node',
            parameters=[{'enable_lane_switch': False}],
            output='screen'
        )
    ])
