from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import (AndSubstitution, LaunchConfiguration,
                                  NotSubstitution)

from launch.actions import (DeclareLaunchArgument, EmitEvent, LogInfo,
                            RegisterEventHandler)

def generate_launch_description():

    declare_use_sim_time_argument = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation/Gazebo clock')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_sim_time_param = {'use_sim_time': use_sim_time}

    planner_yaml = \
        os.path.join(get_package_share_directory('simulation_pkg'), \
        'config', \
        'planner_server.yaml')
    controller_yaml = \
        os.path.join(get_package_share_directory('simulation_pkg'), \
        'config', \
        'controller.yaml')
    bt_navigator_yaml = \
        os.path.join(get_package_share_directory('simulation_pkg'), \
        'config', \
        'bt_navigator.yaml')
    recovery_yaml = \
        os.path.join(get_package_share_directory('simulation_pkg'), \
        'config', \
        'recovery.yaml')
    
    

    return LaunchDescription([
        declare_use_sim_time_argument,
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='log',
            parameters=[planner_yaml, use_sim_time_param]
            ),
        Node(
            name='controller_server',
            package='nav2_controller',
            executable='controller_server',
            output='screen',
            parameters=[controller_yaml, use_sim_time_param]
            ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[bt_navigator_yaml, use_sim_time_param]
            ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='recoveries_server',
            parameters=[recovery_yaml, use_sim_time_param],
            output='screen'
            ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_path_planner',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time},
                        {'autostart': True},
                        {'bond_timeout': 4.0}, # Tăng thời gian giữ kết nối bond
                        {'attempt_respawn_reconfigure': True}, # Tự động thử lại nếu node chưa sẵn sàng
                        {'node_names': ['planner_server', 
                                        'controller_server', 
                                        'bt_navigator',
                                        'recoveries_server']}])
    ])
