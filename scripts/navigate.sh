#!/usr/bin/env bash
# Navigate on a saved map (map_server + AMCL). Set the pose in Foxglove afterwards.
#   navigate.sh [map]          map name in ~/anzym_robot_ws/maps (default: office)
source ~/anzym_robot_ws/scripts/nav_common.sh
name=${1:-office}
[ -f "$MAPS/$name.yaml" ] || { echo "No map $MAPS/$name.yaml"; exit 1; }
start_nav navigate map:="$MAPS/$name.yaml"
echo "Next: Foxglove > Publish pose estimate (where the robot is), then Publish pose (goal)."
