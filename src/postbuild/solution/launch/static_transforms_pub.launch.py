#! /usr/bin/env python3
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    static_tf_pub = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_transform_publisher_body_2_base_link_camera',
        output='screen',
        emulate_tty=True,
        arguments=['0', '0', '0.2', '-1.57', '0', '3.14', 'body', 'base_link_camera']
    )

    static_tf_pub_2 = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_transform_publisher_camera_init_2_base_link_init',
        output='screen',
        emulate_tty=True,
        arguments=['0', '0', '0.2', '-1.57', '0', '3.14', 'camera_init', 'base_link_init']
    )

    return LaunchDescription(
        [
            static_tf_pub,
            static_tf_pub_2
        ]
    )
