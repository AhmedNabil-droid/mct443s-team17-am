from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='estimation_control',
            executable='estimator_node',
            name='state_estimator_node',
            output='screen'
        ),
        Node(
            package='estimation_control',
            executable='controller_node',
            name='motion_controller_node',
            output='screen'
        )
    ])
