#!/usr/bin/env python
# -*- coding: utf-8 -*-

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

def generate_launch_description():

    play_bag = ExecuteProcess(
        cmd=[
            "ros2",
            "bag",
            "play",
            "-s",
            "mcap",
            "--loop",
            "-r 5",
            "/overlay_ws/bags/tb_office_v02/tb_office_v02_0.mcap",
        ],
        output="screen",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        arguments=["-d", "/overlay_ws/src/postbuild/rviz_config/visualize_bag.rviz"],
    )

    ld = LaunchDescription()
    ld.add_action(play_bag)
    ld.add_action(rviz_node)

    return ld
