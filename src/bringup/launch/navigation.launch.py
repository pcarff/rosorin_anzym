"""Autonomous navigation for corvus (Ackermann) on top of the running bringup.

    ros2 launch bringup navigation.launch.py                      # saved map + AMCL
    ros2 launch bringup navigation.launch.py map:=/path/map.yaml
    ros2 launch bringup navigation.launch.py slam:=true           # new map while navigating
    ros2 launch bringup navigation.launch.py slam:=true \
        posegraph:=~/anzym_robot_ws/maps/office start_pose:="x,y,yaw"  # extend a saved map

Needs the bringup service (EKF owns odom->base_footprint, /scan_fixed exists).
Localisation: map_server + AMCL; AMCL starts at init_x/init_y/init_yaw (default: the map
origin, where mapping began; the map manager passes the pose it remembered for the map).
With slam:=true slam_toolbox provides map and map->odom instead (see slam_mapping.launch.py;
start_pose is where the robot is now, e.g. from /amcl_pose before switching).
Nav2 output: controller -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed ->
collision_monitor -> /cmd_vel, the AUTO source of teleop_mode_switcher, so the robot
joystick overrides and the latched e-stop blocks autonomous motion.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NAV_NODES = [
    'controller_server',
    'smoother_server',
    'planner_server',
    'behavior_server',
    'velocity_smoother',
    'collision_monitor',
    'bt_navigator',
    'waypoint_follower',
]


def generate_launch_description():
    pkg_bringup = get_package_share_directory('bringup')
    default_params = os.path.join(pkg_bringup, 'config', 'nav2_params_ackermann.yaml')
    default_map = os.path.expanduser('~/anzym_robot_ws/maps/office.yaml')

    params_file = LaunchConfiguration('params_file')
    map_yaml = LaunchConfiguration('map')
    slam = LaunchConfiguration('slam')
    autostart = LaunchConfiguration('autostart')

    def nav2(package, executable, name, remappings=None):
        return Node(package=package, executable=executable, name=name, output='screen',
                    parameters=[params_file], remappings=remappings or [])

    localization = GroupAction(condition=UnlessCondition(slam), actions=[
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen', parameters=[params_file, {'yaml_filename': map_yaml}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             parameters=[params_file, {
                 'initial_pose.x': LaunchConfiguration('init_x'),
                 'initial_pose.y': LaunchConfiguration('init_y'),
                 'initial_pose.yaw': LaunchConfiguration('init_yaw')}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'autostart': autostart, 'node_names': ['map_server', 'amcl'],
                          'bond_timeout': 10.0}]),
    ])

    slam_mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_bringup, 'launch', 'slam_mapping.launch.py')),
        launch_arguments={'posegraph': LaunchConfiguration('posegraph'),
                          'start_pose': LaunchConfiguration('start_pose')}.items(),
        condition=IfCondition(slam))

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('map', default_value=default_map,
                              description='Saved map yaml (ignored when slam:=true)'),
        DeclareLaunchArgument('slam', default_value='false',
                              description='Run slam_toolbox instead of map_server + AMCL'),
        DeclareLaunchArgument('posegraph', default_value='',
                              description='slam:=true only: saved pose graph to extend'),
        DeclareLaunchArgument('start_pose', default_value='0,0,0',
                              description='slam:=true with posegraph: robot pose "x,y,yaw" in that map'),
        # Values must contain a decimal point (parsed as YAML; AMCL needs doubles).
        DeclareLaunchArgument('init_x', default_value='0.0',
                              description='AMCL start pose x in the map (m)'),
        DeclareLaunchArgument('init_y', default_value='0.0',
                              description='AMCL start pose y in the map (m)'),
        DeclareLaunchArgument('init_yaw', default_value='0.0',
                              description='AMCL start heading in the map (rad)'),
        DeclareLaunchArgument('autostart', default_value='true'),
        localization,
        slam_mapping,
        nav2('nav2_controller', 'controller_server', 'controller_server',
             [('cmd_vel', 'cmd_vel_nav')]),
        nav2('nav2_smoother', 'smoother_server', 'smoother_server'),
        nav2('nav2_planner', 'planner_server', 'planner_server'),
        nav2('nav2_behaviors', 'behavior_server', 'behavior_server'),
        nav2('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother',
             [('cmd_vel', 'cmd_vel_nav')]),
        nav2('nav2_collision_monitor', 'collision_monitor', 'collision_monitor'),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen',
             parameters=[params_file, {'default_nav_to_pose_bt_xml': os.path.join(
                 pkg_bringup, 'behavior_trees', 'navigate_to_pose_ackermann.xml')}]),
        nav2('nav2_waypoint_follower', 'waypoint_follower', 'waypoint_follower'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'autostart': autostart, 'node_names': NAV_NODES,
                          'bond_timeout': 10.0,
                          'attempt_respawn_reconnection': True}]),
    ])
