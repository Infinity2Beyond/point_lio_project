from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os 
from ament_index_python import get_package_share_directory
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.actions import SetParameter

def generate_launch_description():
    
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )

    point_lio_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('point_lio'),
                         'launch', 'point_lio.launch.py') 
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'rviz': 'false'
        }.items()
    )

    start_world_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('simulation_pkg'),
                         'launch', 'start_world.launch.py')
        )
    )

    spawn_robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('simulation_pkg'),
                         'launch', 'spawn_first_robot.launch.py')
        )
    )

    pointcloud2laserscan_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('simulation_pkg'),
                             'launch', '_pointcloud_to_laserscan.launch.py')
            )
        )

    slam_toolbox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('simulation_pkg'),
                         'launch', 'slam_toolbox_sim.launch.py')
        )
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('simulation_pkg'),
                         'launch', 'nav2.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    explorer_node = Node(
        package='frontier_exploration',
        executable='classical_frontier_detector',
        name='classical_frontier_detector',
        output='screen',
        parameters=[
            {"use_sim_time": True},
            {"region_size_thresh_": 100},
            {"robot_width_": 0.15}, 
            {"occupancy_map_topic_": "map"}, 
            {"odom_frame": "odom"}, 
            {"base_frame": "base_footprint"}, 
        ]
    )

    ekf_config_path = os.path.join(get_package_share_directory('simulation_pkg'), 'config', 'ekf.yaml')
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config_path, {'use_sim_time': True}]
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
            ],
    )

    tracker_config_file = os.path.join(get_package_share_directory('simulation_pkg'), 'config', 'marker_tracker.yaml')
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
        ]
    )

    rviz_nav2 = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        arguments=["-d", "/overlay_ws/src/postbuild/rviz_config/nav2.rviz"],
    )

    # =========================================================================
    # CÁC NODE XỬ LÝ TF (ĐÃ ĐƯỢC DỌN DẸP SẠCH KHỎI SỰ XUNG ĐỘT)
    # =========================================================================
    
    # Nối odom -> camera_init để EKF hiểu hệ quy chiếu của Point-LIO
    tf_odom_camera_init = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'odom', 'camera_init']
    )

    # ĐẢO NGƯỢC HƯỚNG: base_footprint làm CHA của body (0.1m lên trên)
    # Khắc phục hoàn toàn lỗi TF bị đứt do có 2 cha
    tf_base_body = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0.1', '0', '0', '0', 'base_footprint', 'body']
    )

    # 3. Sửa lỗi sai tên frame của plugin Livox trong Gazebo
    tf_livox_sensor = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'livox', 'livox_sensor']
    )

    # Node chuyển đổi định dạng CustomMsg sang PointCloud2 
    livox_converter_node = Node(
        package='livox_to_pointcloud2',
        executable='livox_to_pointcloud2_node',
        name='livox_to_pointcloud2_node',
        output='screen',
        parameters=[{'use_sim_time': True}] 
    )

    # 2. Sinh bản đồ 2D trực tiếp từ mây điểm 3D bằng OctoMap
    octomap_server_node = Node(
        package='octomap_server',
        executable='octomap_server_node',
        name='octomap_server',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'resolution': 0.05,
            'frame_id': 'map',
            'base_frame_id': 'base_footprint',
            'sensor_model/max_range': 10.0,
            'pointcloud_min_z': 0.0,
            'pointcloud_max_z': 1.0,
            'occupancy_min_z': 0.15,
            'occupancy_max_z': 1.0,
            'latch': False
        }],
        remappings=[
            ('cloud_in', '/converted_pointcloud2'),
            ('projected_map', '/map')
        ],
        # Ép QoS Durability thành Transient Local để Nav2 chịu nhận Map
        arguments=[
            '--ros-args',
            '--param', 'qos_overrides./map.publisher.durability:=transient_local',
            '--param', 'qos_overrides./map.publisher.reliability:=reliable'
        ]
    )

    # Vì Point-LIO chịu trách nhiệm Odometry, ta nối tĩnh map và odom lại với nhau
    tf_map_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom']
    )

    ekf_config_path = os.path.join(get_package_share_directory('simulation_pkg'), 'config', 'ekf.yaml')
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config_path, {'use_sim_time': True}]
    )

    # CẦU NỐI QUAN TRỌNG NHẤT: Nối đầu ra của Point-LIO vào mô hình Robot
    # Do aft_mapped (cảm biến) thường cao hơn mặt đất (base_footprint) khoảng 0.1m, ta dịch Z xuống -0.1m
    tf_aft_mapped_base = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '-0.1', '0', '0', '0', 'aft_mapped', 'base_footprint']
    )

    # =========================================================================
    # NHÓM SLAM VÀ NAV2
    # =========================================================================
    delayed_slam_nav = TimerAction(
        period=6.0,
        actions=[
            point_lio_launch,
            octomap_server_node,         
            nav2_launch
        ]
    )

    ld = LaunchDescription()
    
    # Khởi tạo giả lập & hiển thị
    ld.add_action(rviz_nav2)
    ld.add_action(use_sim_time_arg)
    ld.add_action(start_world_launch)
    ld.add_action(spawn_robot_launch)

    # Khởi tạo Cây tọa độ (Đã xóa EKF và tf_map_odom)
    ld.add_action(tf_map_odom)           # <--- Nối map -> odom
    ld.add_action(tf_odom_camera_init)
    ld.add_action(tf_aft_mapped_base)
    ld.add_action(tf_livox_sensor)
    
    # Khởi tạo chuyển đổi dữ liệu
    ld.add_action(livox_converter_node)
    # ld.add_action(ekf_node)
    
    # Nhóm bản đồ và điều hướng
    ld.add_action(delayed_slam_nav)

    # Khởi tạo Nhóm tự hành
    ld.add_action(local_explorer)
    ld.add_action(explorer_node)
    ld.add_action(autonomy_node)
    
    # Các node Vision/Tracking (Hiện đang tạm tắt)
    # ld.add_action(pd_find_pattern_node)
    # ld.add_action(tracker_node)

    return ld