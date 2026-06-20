from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='eskf_localisation',
            executable='eskf_node',
            name='eskf_localisation',
            output='screen'
        )
    ])
