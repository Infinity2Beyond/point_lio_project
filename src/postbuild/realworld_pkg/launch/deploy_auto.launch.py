#!/usr/bin/env python
# -*- coding: utf-8 -*-

# Launch file to deploy everything on real robot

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

    livox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('livox_ros_driver2'),
                         'launch', 'mid360.launch.py')
        )
    )

    kobuki_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('kobuki_node'),
                         'launch', 'kobuki.launch.py')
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

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('realworld_pkg'),
                         'launch', 'nav2.launch.py')
        )
    )

    global_explorer_node = Node(
        package='frontier_exploration',
        executable='classical_frontier_detector',
        name='classical_frontier_detector',
        output='screen',
        parameters=[
            {"use_sim_time": False},
            {"region_size_thresh_": 100}, # number of points
            {"robot_width_": 0.15}, # meters
            {"occupancy_map_topic_": "map"}, # occupany grid map topic
            {"odom_frame": "odom"}, # odometry frame
            {"base_frame": "base_link"}, # base frame
        ]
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
        ]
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
            {"enable": False},
        ],
        remappings=[('cmd_vel', '/commands/velocity')
        ],
    )

    autonomy_node = Node(
        package='bhtree',
        executable='autonomy_node.py',
        output='screen',
        arguments= [
            "--ros-args",
            "--log-level",
            "info",
        ]
    )


    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_argument)
    # ld.add_action(kobuki_launch)
    # ld.add_action(livox_launch)
    # ld.add_action(pc2laserscan_launch)
    # ld.add_action(slam_toolbox_launch)
    # ld.add_action(nav2_launch)
    ld.add_action(global_explorer_node)
    ld.add_action(local_explorer)
    # ld.add_action(pd_find_pattern_node)
    # ld.add_action(tracker_node)
    ld.add_action(autonomy_node)
    # ld.add_action(rviz_node)

    return ld
