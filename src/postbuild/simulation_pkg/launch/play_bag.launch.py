#!/usr/bin/env python
# -*- coding: utf-8 -*-

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os 
from ament_index_python import get_package_share_directory
from launch.substitutions import LaunchConfiguration

def generate_launch_description():

    declare_use_sim_time_argument = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation/Gazebo clock')
    use_sim_time = LaunchConfiguration('use_sim_time')

    play_bag = ExecuteProcess(
        cmd=[
            "ros2",
            "bag",
            "play",
            "-s",
            "mcap",
            "--loop",
            "-r 1",
            "/overlay_ws/bags/simbag_calib_detector/simbag_calib_detector_0.mcap",
        ],
        output="screen",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        arguments=["-d", "/overlay_ws/src/postbuild/simulation_pkg/rviz/simulation_rviz.rviz"],
    )


    slam_toolbox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('simulation_pkg'),
                         'launch', 'slam_toolbox_sim.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )
    pd_find_pattern_config_file = os.path.join(get_package_share_directory('simulation_pkg'), 'config', 'marker_detector.yaml')
    pd_find_pattern_node = Node(
            package='pd_find_pattern',
            executable='find_pattern',
            output='screen',
            parameters=[pd_find_pattern_config_file],
            arguments= [
                "--ros-args",
                "--log-level",
                "info",
            ]
    )


    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_argument)
    ld.add_action(play_bag)
    ld.add_action(rviz_node)
    # ld.add_action(slam_toolbox_launch)
    ld.add_action(pd_find_pattern_node)

    return ld
