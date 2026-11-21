#!/usr/bin/env bash
# Start a brand-new map (slam_toolbox) with Nav2, so you can drive by joystick or send goals.
# The map origin is wherever the robot is now. Save with save_map.sh <name>.
#   new_map.sh
source ~/anzym_robot_ws/scripts/nav_common.sh
start_nav new_map slam:=true
echo "Drive slowly (joystick or short Foxglove goals). Do NOT use Publish pose estimate."
echo "When done: $SCRIPTS/save_map.sh <name>"
