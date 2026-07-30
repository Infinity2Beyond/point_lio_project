#!/usr/bin/env python
# -*- coding: utf-8 -*-

# Launch file to play rosbag. So we can test and calibrate param for marker detector and tracker.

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
        default_value='false',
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
            # "/overlay_ws/bags/realbag_XO/realbag_XO_0.mcap",
            # "/overlay_ws/bags/realbag_O1/realbag_O1_0.mcap",
            "/overlay_ws/bags/realbag_XT/realbag_XT_0.mcap"
            # "/overlay_ws/bags/realbag_test1/realbag_test1_0.mcap"
        ],
        output="screen",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        arguments=["-d", "/overlay_ws/src/postbuild/realworld_pkg/rviz/nav2.rviz"],
    )

    static_transforms_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('realworld_pkg'),
                         'launch', 'static_transforms_pub.launch.py')
        )
    )

    pc2laserscan_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('realworld_pkg'),
                         'launch', 'pointcloud_to_laserscan.launch.py')
        )
    )

    slam_toolbox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('realworld_pkg'),
                         'launch', 'slam_toolbox_real.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    pd_find_pattern_config_file = os.path.join(get_package_share_directory('realworld_pkg'), 'config', 'marker_detector.yaml')
    pd_find_pattern_node = Node(
        package='pd_find_pattern',
        executable='find_pattern',
        output='screen',
        parameters=[pd_find_pattern_config_file],
        arguments= [
            "--ros-args",
            "--log-level",
            "info",
        ],
        # prefix=["gdbserver localhost:2345"],
    )

    tracker_config_file = os.path.join(get_package_share_directory('realworld_pkg'), 'config', 'marker_tracker.yaml')
    tracker_node = Node(
        package='markers_tracker',
        executable='markers_tracker',
        output='screen',
        arguments= [
            "--ros-args",
            "--log-level",
            "info",
        ],
        parameters=[tracker_config_file]
        # prefix=["gdbserver localhost:2345"],
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('realworld_pkg'),
                         'launch', 'nav2.launch.py')
        )
    )

    local_explorer = Node(
        package='bhtree',
        executable='local_explorer.py',
        output='screen',
        arguments= [
            "--ros-args",
            "--log-level",
            "info",
        ],
        parameters=[
            {"enable": True},
        ],
        remappings=[('cmd_vel', '/commands/velocity')
        ],
    )


    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_argument)
    ld.add_action(play_bag)
    ld.add_action(rviz_node)
    # ld.add_action(static_transforms_launch)
    ld.add_action(pc2laserscan_launch)
    ld.add_action(local_explorer)
    ld.add_action(slam_toolbox_launch)
    ld.add_action(nav2_launch)
    # ld.add_action(pd_find_pattern_node)
    # ld.add_action(tracker_node)

    return ld
