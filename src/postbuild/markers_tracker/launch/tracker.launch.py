from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='markers_tracker',
            executable='markers_tracker',
            output='screen',
            arguments= [
                "--ros-args",
                "--log-level",
                "info",
            ],
            # prefix=["gdbserver localhost:2345"],
            ),

    ])
