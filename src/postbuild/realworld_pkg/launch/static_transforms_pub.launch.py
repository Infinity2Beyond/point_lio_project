#! /usr/bin/env python3
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    static_tf_pub = Node( # Only use for bag file
        package='tf2_ros',
        executable='static_transform_publisher',
        name='baselink_gyrolink_static_tf',
        output='screen',
        emulate_tty=True,
        arguments=[
        '--x', '0.056',
        '--y', '0.062',
        '--z', '0.0202',
        '--roll', '0.0',
        '--pitch', '0.0',
        '--yaw', '0.0',
        '--frame-id', 'base_link',
        '--child-frame-id', 'gyro_link'
        ]
    )

    # static_tf_pub_2 = Node(
    #     package='tf2_ros',
    #     executable='static_transform_publisher',
    #     name='static_transform_publisher_camera_init_2_base_link_init',
    #     output='screen',
    #     emulate_tty=True,
    #     arguments=['0', '0', '0.2', '-1.57', '0', '3.14', 'camera_init', 'base_link_init']
    # )

    return LaunchDescription(
        [
            static_tf_pub,
            # static_tf_pub_2
        ]
    )
