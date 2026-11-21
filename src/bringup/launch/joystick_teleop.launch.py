import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

def generate_launch_description():
    enable_camera_arg = DeclareLaunchArgument(
        'enable_camera',
        default_value='true',
        description='Enable 3D Depth / RGB Camera driver'
    )
    enable_lidar_arg = DeclareLaunchArgument(
        'enable_lidar',
        default_value='true',
        description='Enable 2D DToF LIDAR driver'
    )
    use_ekf_arg = DeclareLaunchArgument(
        'use_ekf',
        default_value='true',
        description='EKF (wheel cmd + gyro) owns /odom and the odom TF. '
                    'false = legacy open-loop odometry from odom_publisher'
    )
    enable_foxglove_arg = DeclareLaunchArgument(
        'enable_foxglove',
        default_value='true',
        description='Foxglove WebSocket bridge on port 8765'
    )
    use_ekf = LaunchConfiguration('use_ekf')
    legacy_odom = PythonExpression(["'", use_ekf, "' != 'true'"])

    # 1. Base STM32 Hardware Driver Node (communicates over serial with STM32 board)
    driver_node = Node(
        package='ros_robot_controller',
        executable='ros_robot_controller_node',
        name='ros_robot_controller',
        output='screen',
    )

    # 2. Ackermann Kinematics & Motor/Steering Drive Node (converts cmd_vel into wheel motor speed & steering servo angle)
    motor_steering_node = Node(
        package='controller',
        executable='odom_publisher',
        name='odom_publisher',
        output='screen',
        parameters=[
            {'machine_type': 'ROSOrin_Acker',
             'pub_odom_topic': True,
             # cmd_vel convention: linear.x m/s, angular.z yaw rate rad/s
             'max_steering_angle_deg': 45.0,
             'cmd_timeout_sec': 0.5,
             'publish_odom': legacy_odom,
             'pub_odom_tf': legacy_odom}
        ]
    )

    # 2.1 Odometry EKF (robot_localization): fuses commanded velocity (/odom_raw)
    #     with the bias-corrected gyro (/imu); publishes /odom and odom->base_footprint.
    imu_relay_node = Node(
        package='peripherals',
        executable='imu_bias_relay',
        name='imu_bias_relay',
        output='screen',
        remappings=[('imu_raw', '/ros_robot_controller/imu_raw'),
                    ('odom_raw', '/odom_raw'),
                    ('imu', '/imu')],
    )
    imu_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_imu_tf',
        # HiWonder URDF (acker.xacro) imu_joint
        arguments=['--x', '0.04', '--y', '-0.015', '--z', '0.05', '--yaw', '1.57',
                   '--frame-id', 'base_link', '--child-frame-id', 'imu_link'],
    )
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[os.path.join(get_package_share_directory('bringup'), 'config', 'ekf.yaml')],
        remappings=[('odometry/filtered', '/odom')],
        condition=IfCondition(use_ekf),
    )

    # 3. Wireless Joystick Controller Node (maps wireless gamepad sticks to cmd_vel)
    joystick_node = Node(
        package='peripherals',
        executable='joystick_control',
        name='joystick_control',
        output='screen',
        parameters=[
            {'max_linear': 0.5,
             'max_angular': 2.0,
             'max_steering_angle_deg': 45.0,
             'wheelbase': 0.17706}
        ]
    )

    # 3.4 Rosbridge WebSocket Server Node (for GCS network connection)
    rosbridge_node = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_websocket',
        output='screen',
        parameters=[{'port': 9090, 'address': '0.0.0.0'}]
    )

    rosapi_node = Node(
        package='rosapi',
        executable='rosapi_node',
        name='rosapi',
        output='screen'
    )

    # 3.5 Teleop Mode Switcher & Heartbeat Watchdog Node
    teleop_mode_switcher_node = Node(
        package='peripherals',
        executable='teleop_mode_switcher',
        name='teleop_mode_switcher',
        output='screen',
        parameters=[
            {'default_mode': 'LOCAL',
             'heartbeat_timeout_sec': 2.0}
        ]
    )

    # 4. OLED Info Display Node (shows live IP address, hostname, battery voltage, and CPU temp)
    oled_node = Node(
        package='bringup',
        executable='oled_info_node',
        name='oled_info_node',
        output='screen',
    )

    # 4b. Map manager + mission executor (GCS map management and waypoint missions)
    map_manager_node = Node(package='bringup', executable='map_manager',
                            name='map_manager', output='screen')
    mission_executor_node = Node(package='bringup', executable='mission_executor',
                                 name='mission_executor', output='screen')

    # 5. 3D Camera Launch Integration
    try:
        peripherals_path = get_package_share_directory('peripherals')
    except Exception:
        peripherals_path = os.path.expanduser('~/anzym_robot_ws/src/peripherals')

    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_path, 'launch', 'depth_camera.launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('enable_camera'))
    )

    lidar_node = Node(
        package='ldlidar_stl_ros2',
        executable='ldlidar_stl_ros2_node',
        name='ldlidar_published',
        output='screen',
        # The serial open can fail if a previous instance still holds the port
        # (seen on a quick restart, 2026-11-19); retry instead of running blind.
        respawn=True,
        respawn_delay=3.0,
        parameters=[{
            'product_name': 'LDLiDAR_LD19',
            'port_name': '/dev/ttyCH341USB0',
            'port_baudrate': 230400,
            'frame_id': 'lidar_frame',
            'topic_name': 'scan',
            'laser_scan_dir': True,
            'enable_angle_crop_func': False
        }],
        condition=IfCondition(LaunchConfiguration('enable_lidar'))
    )

    lidar_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_lidar_tf',
        # Lidar centre 0.011 m ahead of base_link (HiWonder URDF; tape 2026-11-21: lidar centre
        # to front-most point 0.13 m, M4 - was 0.115, wrong). Height 0.164 m above the floor by
        # tape 2026-11-21 (URDF says 0.136); base_link is at floor level.
        arguments=['0.011', '0', '0.164', '0', '0', '0', 'base_link', 'lidar_frame']
    )

    # Depth camera mount. x 0.057 m ahead: HiWonder URDF (acker.xacro). Height 0.125 m and
    # pitch 6.5 deg nose-down (0.113 rad): floor-plane fit 2026-11-21 (floor residual 1.3 mm;
    # URDF said 0.120 m, level). Roll measured 0.5 deg, left at 0.
    # Legacy argument order: x y z yaw pitch roll parent child.
    camera_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_camera_tf',
        arguments=['0.057', '0', '0.125', '0', '0.113', '0', 'base_link', 'camera_link0'],
        condition=IfCondition(LaunchConfiguration('enable_camera'))
    )

    # Small obstacle cloud for Nav2 (local/global costmap voxel layer, collision monitor):
    # 4-40 cm above the floor, within 2.5 m, one point per 5 cm voxel, ~5 Hz (from the depth image).
    depth_obstacle_filter_node = Node(
        package='peripherals',
        executable='depth_obstacle_filter',
        name='depth_obstacle_filter',
        output='screen',
        remappings=[('depth_in', '/depth_cam/depth0/image_raw'),
                    ('camera_info', '/depth_cam/depth0/camera_info'),
                    ('cloud_out', '/depth_cam/obstacles')],
        condition=IfCondition(LaunchConfiguration('enable_camera'))
    )

    # Fixed-size scans for slam_toolbox (LD19 emits 501-505 points per revolution).
    scan_normalizer_node = Node(
        package='peripherals',
        executable='scan_normalizer',
        name='scan_normalizer',
        output='screen',
        parameters=[{'num_bins': 500}],
        remappings=[('scan_in', '/scan'), ('scan_out', '/scan_fixed')],
        condition=IfCondition(LaunchConfiguration('enable_lidar'))
    )

    foxglove_node = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        output='screen',
        parameters=[{'port': 8765, 'address': '0.0.0.0',
                     'send_buffer_limit': 10000000,
                     'max_qos_depth': 10}],
        condition=IfCondition(LaunchConfiguration('enable_foxglove'))
    )

    base_to_footprint_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_footprint_tf',
        arguments=['0', '0', '0', '0', '0', '0', 'base_footprint', 'base_link']
    )

    # 6. Web Video Server for GCS streaming
    web_video_server_node = Node(
        package="web_video_server",
        executable="web_video_server",
        name="web_video_server",
        output="screen",
        parameters=[{
            "port": 8080,
            "address": "0.0.0.0"
        }]
    )

    # 7. Vehicle Core Telemetry & Failsafe Node
    telemetry_node = Node(
        package="vehicle_core",
        executable="telemetry_node",
        name="telemetry_node",
        output="screen",
    )

    return LaunchDescription([
        enable_camera_arg,
        enable_lidar_arg,
        use_ekf_arg,
        enable_foxglove_arg,
        driver_node,
        motor_steering_node,
        imu_relay_node,
        imu_tf_node,
        ekf_node,
        joystick_node,
        rosbridge_node,
        rosapi_node,
        teleop_mode_switcher_node,
        oled_node,
        map_manager_node,
        mission_executor_node,
        camera_launch,
        camera_tf_node,
        depth_obstacle_filter_node,
        lidar_node,
        lidar_tf_node,
        base_to_footprint_tf_node,
        scan_normalizer_node,
        foxglove_node,
        web_video_server_node,
        telemetry_node,
    ])
