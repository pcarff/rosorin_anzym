"""SLAM mapping session for corvus. Run alongside the bringup service.

    ros2 launch bringup slam_mapping.launch.py

Requires the bringup (rosorin_bringup.service) to be running: it provides /scan_fixed
(scan_normalizer), and /odom plus the odom->base_footprint TF (EKF).

Uses slam_toolbox's stock synchronous launch (a lifecycle node that it configures and
activates) with our parameters, so every scan is processed.

Save the map when finished:
    ros2 run nav2_map_server map_saver_cli -f ~/anzym_robot_ws/maps/<name> \
        --ros-args -p save_map_timeout:=10000.0
    ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
        "{filename: '/home/pcarff/anzym_robot_ws/maps/<name>'}"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('bringup'), 'config', 'mapper_params_sync.yaml')
    params_arg = DeclareLaunchArgument(
        'slam_params_file', default_value=default_params,
        description='slam_toolbox parameters')

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('slam_toolbox'), 'launch', 'online_sync_launch.py')),
        launch_arguments={
            'slam_params_file': LaunchConfiguration('slam_params_file'),
            'use_sim_time': 'false',
            'autostart': 'true',
        }.items(),
    )

    return LaunchDescription([params_arg, slam])
