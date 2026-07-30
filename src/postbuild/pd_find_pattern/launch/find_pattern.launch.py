from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='pd_find_pattern',
            executable='find_pattern',
            output='screen'),
    ])
