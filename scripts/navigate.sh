#!/usr/bin/env bash
# Navigate on a saved map (map_server + AMCL).
#   navigate.sh [map] [x,y,yaw]   map name in ~/anzym_robot_ws/maps (default: office);
#                                 AMCL starts at x,y,yaw (the map manager passes the pose it
#                                 remembered in <map>.pose.json), else at the map origin.
source ~/anzym_robot_ws/scripts/nav_common.sh
name=${1:-office}
pose=${2:-}
[ -f "$MAPS/$name.yaml" ] || { echo "No map $MAPS/$name.yaml"; exit 1; }
args=(map:="$MAPS/$name.yaml")
if [ -n "$pose" ]; then
  IFS=, read -r px py pyaw <<<"$pose"
  # %.3f: launch arguments are parsed as YAML and AMCL needs doubles, not ints
  args+=(init_x:="$(printf %.3f "$px")" init_y:="$(printf %.3f "$py")" init_yaw:="$(printf %.3f "$pyaw")")
fi
start_nav navigate "${args[@]}"
if [ -n "$pose" ]; then
  echo "Started at $pose. Check in Foxglove that the red scan sits on the walls; if not: Find me or Publish pose estimate."
else
  echo "Next: Foxglove > Publish pose estimate (where the robot is), then Publish pose (goal)."
fi
