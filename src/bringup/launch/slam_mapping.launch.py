"""SLAM mapping session for corvus. Run alongside the bringup service.

    ros2 launch bringup slam_mapping.launch.py                 # new map
    ros2 launch bringup slam_mapping.launch.py posegraph:=~/anzym_robot_ws/maps/office \\
        start_pose:="3.15,-1.65,0.05"                          # extend a saved map

Requires the bringup (rosorin_bringup.service) to be running: it provides /scan_fixed
(scan_normalizer), and /odom plus the odom->base_footprint TF (EKF).

Runs slam_toolbox's synchronous node (lifecycle; configured and activated here) with our
parameters, so every scan is processed.

Extending: `posegraph` is a pose graph saved with serialize_map (path without the
.posegraph/.data extension). slam_toolbox loads it and keeps mapping, so new areas are
added to the same map frame. `start_pose` is "x,y,yaw" (m, m, rad) in that map: where the
robot is right now. Get it from AMCL (`ros2 topic echo --once /amcl_pose`) or use
"0,0,0" if the robot is back where the original mapping began. A wrong start pose
corrupts the map, so check in Foxglove that the scan lines up before driving.

Save the map when finished: ~/anzym_robot_ws/scripts/save_map.sh <name>
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction,
                            RegisterEventHandler)
from launch.events import matches_action
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def parse_start_pose(text: str) -> list:
    """'x,y,yaw' -> [x, y, yaw] floats."""
    parts = [p for p in text.replace(' ', ',').split(',') if p]
    if len(parts) != 3:
        raise ValueError(f"start_pose must be 'x,y,yaw', got {text!r}")
    return [float(p) for p in parts]


def slam_params(posegraph: str, start_pose: str) -> dict:
    """Extra slam_toolbox parameters for extending a saved pose graph ({} for a new map)."""
    if not posegraph:
        return {}
    base = os.path.expanduser(posegraph)
    for ext in ('.posegraph', '.data'):
        if base.endswith(ext):
            base = base[:-len(ext)]
    missing = [base + ext for ext in ('.posegraph', '.data') if not os.path.isfile(base + ext)]
    if missing:
        raise FileNotFoundError(f"pose graph files not found: {', '.join(missing)}")
    return {'map_file_name': base, 'map_start_pose': parse_start_pose(start_pose)}


def launch_slam(context):
    params_file = context.launch_configurations['slam_params_file']
    posegraph = context.launch_configurations['posegraph']
    start_pose = context.launch_configurations['start_pose']
    extra = slam_params(posegraph, start_pose)

    node = LifecycleNode(
        package='slam_toolbox', executable='sync_slam_toolbox_node', name='slam_toolbox',
        namespace='', output='screen',
        parameters=[params_file, {'use_lifecycle_manager': False, 'use_sim_time': False}, extra])
    configure = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(node),
        transition_id=Transition.TRANSITION_CONFIGURE))
    activate = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=node, start_state='configuring', goal_state='inactive',
        entities=[EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(node),
            transition_id=Transition.TRANSITION_ACTIVATE))]))
    note = (f"Extending {extra['map_file_name']} from start pose {extra['map_start_pose']}"
            if extra else 'Starting a new map')
    return [LogInfo(msg=f'[slam_mapping] {note}'), node, configure, activate]


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('bringup'), 'config', 'mapper_params_sync.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('slam_params_file', default_value=default_params,
                              description='slam_toolbox parameters'),
        DeclareLaunchArgument('posegraph', default_value='',
                              description='Saved pose graph to extend (no extension); empty = new map'),
        DeclareLaunchArgument('start_pose', default_value='0,0,0',
                              description='Robot pose "x,y,yaw" in the saved map when extending'),
        OpaqueFunction(function=launch_slam),
    ])
