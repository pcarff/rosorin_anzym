#!/bin/bash
# ==============================================================================
# Main Robot Bringup Launcher (Runs on Robot)
# Launches STM32 hardware driver, motor & steering drive, wireless joystick, and OLED display
# ==============================================================================

set -e
source /opt/ros/jazzy/setup.bash

ROBOT_WS="${HOME:-/home/pcarff}/anzym_robot_ws"
if [ -f "${ROBOT_WS}/install/setup.bash" ]; then
    source "${ROBOT_WS}/install/setup.bash"
elif [ -f "/home/pcarff/anzym_robot_ws/install/setup.bash" ]; then
    source "/home/pcarff/anzym_robot_ws/install/setup.bash"
else
    echo "Error: Workspace not built yet. Please run ~/anzym_robot_ws/scripts/build.sh first."
    exit 1
fi

# Clean up any lingering background node instances before launching
pkill -9 -f "ros_robot_controller_node" 2>/dev/null || true
pkill -9 -f "odom_publisher" 2>/dev/null || true
pkill -9 -f "joystick_control" 2>/dev/null || true
pkill -9 -f "teleop_mode_switcher" 2>/dev/null || true
pkill -9 -f "oled_info_node" 2>/dev/null || true
pkill -9 -f "map_manager" 2>/dev/null || true
pkill -9 -f "mission_executor" 2>/dev/null || true
pkill -9 -f "rosbridge_websocket" 2>/dev/null || true
pkill -9 -f "web_video_server" 2>/dev/null || true
pkill -9 -f "ldlidar_stl_ros2_node" 2>/dev/null || true
pkill -9 -f "aurora930_node" 2>/dev/null || true
pkill -9 -f "imu_bias_relay" 2>/dev/null || true
pkill -9 -f "scan_normalizer" 2>/dev/null || true
pkill -9 -f "robot_localization/ekf_node" 2>/dev/null || true
pkill -9 -f "foxglove_bridge" 2>/dev/null || true
sleep 0.5

export MACHINE_TYPE="ROSOrin_Acker"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

# Process cleanup on exit
trap 'kill $(jobs -p) 2>/dev/null || true' EXIT SIGINT SIGTERM

echo "Starting ROSOrin Ackermann Robot (Hardware, Motors, Steering, Joystick, OLED)..."
exec ros2 launch bringup joystick_teleop.launch.py
