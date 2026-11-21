# Shared by navigate.sh, new_map.sh, extend_map.sh. Source it; do not run it.
set -eo pipefail
source /opt/ros/jazzy/setup.bash             # ROS setup files break under set -u
source ~/anzym_robot_ws/install/setup.bash
set -u
MAPS=~/anzym_robot_ws/maps
SCRIPTS=~/anzym_robot_ws/scripts
mkdir -p ~/slam_logs

# Current AMCL pose as "x,y,yaw", or nothing if AMCL is not publishing.
amcl_pose() {
  timeout 6 ros2 topic echo --once /amcl_pose geometry_msgs/msg/PoseWithCovarianceStamped 2>/dev/null |
    python3 -c '
import math, sys, yaml
try:
    p = yaml.safe_load(sys.stdin.read().split("---")[0])["pose"]["pose"]
except Exception:
    sys.exit(0)
q = p["orientation"]
yaw = math.atan2(2 * (q["w"] * q["z"] + q["x"] * q["y"]), 1 - 2 * (q["y"] ** 2 + q["z"] ** 2))
pos = p["position"]
print("%.3f,%.3f,%.3f" % (pos["x"], pos["y"], yaw))'
}

# Start navigation.launch.py in the background with the given arguments; wait until active.
start_nav() {
  local tag=$1; shift
  "$SCRIPTS/stop_navigation.sh" >/dev/null 2>&1 || true
  sleep 2
  local log=~/slam_logs/${tag}_$(date +%Y%m%d_%H%M%S).log
  setsid nohup ros2 launch bringup navigation.launch.py "$@" >"$log" 2>&1 </dev/null &
  echo "Starting ($*), log: $log"
  for _ in $(seq 60); do
    if grep -q "lifecycle_manager_navigation.*Managed nodes are active" "$log"; then
      echo "Navigation is up."
      return 0
    fi
    if ! pgrep -f "[n]avigation.launch.py" >/dev/null; then
      echo "Launch exited. Last lines:"; tail -20 "$log"; return 1
    fi
    sleep 1
  done
  echo "Still starting after 60 s; check $log"
}
