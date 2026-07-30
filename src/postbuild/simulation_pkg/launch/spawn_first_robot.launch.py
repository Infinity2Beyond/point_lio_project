#!/usr/bin/python3
# -*- coding: utf-8 -*-
import random

from launch_ros.actions import Node
from launch import LaunchDescription
from launch.substitutions import Command, LaunchConfiguration
import launch_ros
import os
from ament_index_python.packages import get_package_share_directory
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():


    # Position and orientation
    # [X, Y, Z]
    position = [0.0, 0.0, 0.01]
    # [Roll, Pitch, Yaw]
    orientation = [0.0, 0.0, 0.0]

    entity_name = 'tb2'
    
    pkg_share = get_package_share_directory('simulation_pkg')
    default_model_path = os.path.join(pkg_share, 'urdf/kobuki_hexagons_livox.urdf.xacro')
    robot_description_raw = Command(['xacro ', default_model_path])
    
    robot_state_publisher = Node(
                                package='robot_state_publisher',
                                executable='robot_state_publisher',
                                name='robot_state_publisher',
                                output='screen',
                                # namespace=entity_name,
                                parameters=[{
                                            'use_sim_time': LaunchConfiguration('use_sim_time'),
                                            'robot_description': ParameterValue(robot_description_raw, value_type=str),
                                            # 'frame_prefix': entity_name + '/'
                                            }]
                                )

    # Spawn ROBOT Set Gazebo
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_entity',
        output='screen',
        arguments=['-entity',
                   entity_name,
                   '-x', str(position[0]), '-y', str(position[1]
                                                     ), '-z', str(position[2]),
                   '-R', str(orientation[0]), '-P', str(orientation[1]
                                                        ), '-Y', str(orientation[2]),
                   '-topic', '/robot_description'
                   ]
    )

    

    # create and return launch description object
    return LaunchDescription(
        [
            spawn_robot,
            robot_state_publisher
        ]
    )
