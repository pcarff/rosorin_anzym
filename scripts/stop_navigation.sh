#!/usr/bin/env bash
# Stop navigation.launch.py and every Nav2 node it started. Stopping only the launch
# process can leave its children running, and a second launch then duplicates them.
pkill -INT -f "[n]avigation.launch.py" 2>/dev/null
sleep 3
pkill -INT -f "[/]opt/ros/jazzy/lib/nav2_" 2>/dev/null
sleep 3
pkill -9 -f "[/]opt/ros/jazzy/lib/nav2_" 2>/dev/null
left=$(pgrep -fc "[/]opt/ros/jazzy/lib/nav2_")
echo "Nav2 processes left: ${left:-0}"
