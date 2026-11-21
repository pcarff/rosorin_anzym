#!/usr/bin/env bash
# Stop navigation.launch.py and every Nav2 and slam_toolbox node it started. Stopping only
# the launch process can leave its children running, and a second launch then duplicates
# them. slam_toolbox (new map / extend) lives outside lib/nav2_*: on 2026-11-21 an extend
# session's slam_toolbox survived "stop", and the next "new map" ran two SLAM nodes at once
# (two map->odom publishers, jittery pose, a mixed-up saved map).
NODES="[/]opt/ros/jazzy/lib/(nav2_|slam_toolbox/)"
pkill -INT -f "[n]avigation.launch.py" 2>/dev/null
sleep 3
pkill -INT -f "$NODES" 2>/dev/null
sleep 3
pkill -9 -f "$NODES" 2>/dev/null
sleep 1
left=$(pgrep -fc "$NODES")
echo "Nav2/SLAM processes left: ${left:-0}"
