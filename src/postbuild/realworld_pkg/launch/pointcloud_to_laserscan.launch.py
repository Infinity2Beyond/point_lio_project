from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    PI = 3.14159265359

    common_params_1 = {
                # 'target_frame': 'livox', # consider change to base_link to work with local exploration
                'target_frame': 'base_link',
                'transform_tolerance': 0.1,
                'min_height': 0.2,
                'max_height': 0.25,
                'angle_increment': 0.0087,  # M_PI/360.0
                'scan_time': 0.3333,
                'range_min': 0.25,
                'range_max': 4.0,
                'use_inf': True,
                'inf_epsilon': 1.0
    }

    common_params_2 = {
                # 'target_frame': 'livox', # consider change to base_link to work with local exploration
                'target_frame': 'base_link',
                'transform_tolerance': 0.1,
                'min_height': 0.05,
                'max_height': 0.2,
                'angle_increment': 0.0087,  # M_PI/360.0
                'scan_time': 0.3333,
                'range_min': 0.55,
                'range_max': 4.0,
                'use_inf': True,
                'inf_epsilon': 1.0
    }

    return LaunchDescription([
        Node(
            package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
            remappings=[('cloud_in', 'livox/lidar'),
                        ('scan', 'scan')],
            parameters=[common_params_1, 
                        {
                            'angle_min': -PI, 
                            'angle_max': PI, 
                        }],
            name='pointcloud_to_laserscan',
        ),
        Node(
            package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
            remappings=[('cloud_in', 'livox/lidar'),
                        ('scan', 'scan_2')],
            parameters=[common_params_2, 
                        {
                            'angle_min': -PI, 
                            'angle_max': PI, 
                        }],
            name='pointcloud_to_laserscan',
        )
    ])