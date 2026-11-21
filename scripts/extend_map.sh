#!/usr/bin/env bash
# Keep mapping on top of a saved map: new areas are added in the same map frame.
#   extend_map.sh [map] [x,y,yaw]
# Without x,y,yaw the robot's current AMCL pose is used, so run navigate.sh first and set
# the pose in Foxglove until the scan sits on the walls. Use 0,0,0 only if the robot is
# exactly where the original mapping started. Save with save_map.sh <map> when done.
source ~/anzym_robot_ws/scripts/nav_common.sh
name=${1:-office}
pose=${2:-}
[ -f "$MAPS/$name.posegraph" ] || { echo "No pose graph $MAPS/$name.posegraph (saved with save_map.sh?)"; exit 1; }
if [ -z "$pose" ]; then
  pose=$(amcl_pose)
  [ -n "$pose" ] || { echo "No AMCL pose. Run navigate.sh $name and set the pose first, or pass x,y,yaw."; exit 1; }
  echo "Using the current AMCL pose: $pose"
fi
start_nav extend_map slam:=true posegraph:="$MAPS/$name" start_pose:="$pose"
echo "Check in Foxglove that the red scan sits on the map walls BEFORE driving."
echo "Do NOT use Publish pose estimate. When done: $SCRIPTS/save_map.sh $name"
