#!/usr/bin/env bash
# Save the current SLAM map (occupancy grid + pose graph) as ~/anzym_robot_ws/maps/<name>.
# Existing files of that name are moved to maps/backup/<name>_<timestamp>.* first.
#   save_map.sh office
set -eo pipefail
source /opt/ros/jazzy/setup.bash             # ROS setup files break under set -u
set -u
name=${1:?usage: save_map.sh <name>}
maps=~/anzym_robot_ws/maps
mkdir -p "$maps/backup"
stamp=$(date +%Y%m%d_%H%M%S)
for ext in pgm yaml posegraph data; do
  [ -f "$maps/$name.$ext" ] && mv "$maps/$name.$ext" "$maps/backup/${name}_$stamp.$ext"
done
ros2 run nav2_map_server map_saver_cli -f "$maps/$name" --ros-args -p save_map_timeout:=10000.0
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$maps/$name'}"
ls -l "$maps/$name".*
echo "Previous version (if any): $maps/backup/${name}_$stamp.*"
