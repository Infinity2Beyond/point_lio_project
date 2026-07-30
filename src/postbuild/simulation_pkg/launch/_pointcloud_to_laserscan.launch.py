from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='pointcloud_to_laserscan', 
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan_livox',
            remappings=[
                # Nhận đám mây điểm 3D đã được FAST_LIO khử nhiễu và nối vào thân xe
                ('cloud_in', '/cloud_registered_body'),
                # Xuất ra tia laser 2D cho SLAM Toolbox
                ('scan', '/scan')
            ],
            parameters=[{
                'target_frame': 'base_footprint', # Phóng tia laser từ tâm gầm xe
                'transform_tolerance': 0.01,
                'min_height': 0.15,               # Cắt bỏ mặt đất (dưới 15cm)
                'max_height': 1.5,                # Cắt bỏ trần nhà (trên 1.5m)
                'angle_min': -3.14159,            # Quét đủ 360 độ (Livox Mid-360)
                'angle_max': 3.14159,
                'angle_increment': 0.0087,
                'scan_time': 0.1,                 # 10Hz (tốc độ xuất của FAST_LIO)
                'range_min': 0.2,
                'range_max': 8.0,
                'use_inf': True,
                'inf_epsilon': 1.0
            }],
            arguments=[
                '--ros-args',
                '--param', 'qos_overrides./scan.publisher.reliability:=reliable'
            ]
        )
    ])