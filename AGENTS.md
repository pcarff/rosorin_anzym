# AGENTS.md — ROSOrin Ackermann Robot (`anzym_rosorin`)

## Subsystem Architecture
- **Robot Platform**: HiWonder ROSOrin Ackermann Drive AMR.
- **Environment**: ROS 2 Jazzy Jalisco on Jetson Orin Nano / Ubuntu 24.04 LTS.
- **Microcontroller**: STM32 Baseboard communicating via USB Serial (`/dev/ttyACM0`).
- **Sensors**: LD19 LIDAR (`/dev/lidar`, topic `/scan`), Deptrum Aurora 930 3D Depth Camera (`/depth_cam/rgb0/image_raw`).
- **Kinematics**: Ackermann. `cmd_vel` is the standard convention: linear.x m/s, angular.z **yaw rate rad/s**. `controller/ackermann.py` converts to steering `atan(L·ω/v)` (L = 0.17706 m), clamps to ±45°, and drives the rear wheels with the yaw rate actually achieved. A stopped Ackermann chassis cannot turn; a command with linear.x = 0 and angular.z ≠ 0 only pre-positions the steering, as if driving at `standstill_ref_speed` (0.3 m/s, same parameter in `joystick_control` and `odom_publisher`), and an all-zero command centres it.
- **Odometry**: `odom_publisher` publishes commanded velocity on `/odom_raw`; `robot_localization` EKF (`bringup/config/ekf.yaml`) fuses it with the bias-corrected gyro (`imu_bias_relay` → `/imu`) and owns `/odom` + `odom→base_footprint`. Launch arg `use_ekf:=false` restores legacy open-loop odometry.
- **Scans**: LD19 emits 501–505 points/rev; `scan_normalizer` republishes fixed 500-bin scans on `/scan_fixed`. SLAM must use `/scan_fixed` (slam_toolbox drops scans whose point count changes).
- **Command path / safety**: only `teleop_mode_switcher` publishes `/controller/cmd_vel` (joystick > GCS > `/cmd_vel` autonomy; latched e-stop on `/emergency_stop`). The drive node stops the motors after 0.5 s without commands.
- **Navigation**: Nav2 stack with TEB Local Planner (`teb_local_planner`).

## Build & Verification Commands
- **Build**: `colcon build --symlink-install`
- **Deploy to Robot**: `./manage_workspace.sh deploy`
- **Check Service**: `./manage_workspace.sh status`
- **Direct Servo Diagnosis**: `./scripts/diagnose_servo.sh`

## Key Constraints
- Steering limits: Servo angles must strictly stay within `[-0.785, 0.785]` radians (~45 degrees). Enforced by `max_steering_angle_deg: 45.0` (odom_publisher, joystick_control).
- Mapping and navigation: operate with the scripts in `~/anzym_robot_ws/scripts` (`navigate.sh [map]`, `new_map.sh`, `extend_map.sh [map] [x,y,yaw]`, `save_map.sh <name>`, `stop_navigation.sh`) or from the GCS Maps & missions tab. Guide: `docs/operations/CORVUS_MAPPING_AND_NAVIGATION.md` (repo root). Underneath: `navigation.launch.py` (map_server + AMCL, or `slam:=true [posegraph:= start_pose:=]`) and `slam_mapping.launch.py` (sync slam_toolbox on `/scan_fixed`). Visualise with Foxglove at `ws://<robot>:8765`.
- `bringup/map_manager.py` and `bringup/mission_executor.py` (started by bringup) expose maps and waypoint missions to the GCS as JSON on std_msgs/String topics (`/map_manager/*`, `/mission/*`). Missions are stored per map in `maps/<map>.missions.json`; waypoint commands only from `~/anzym_robot_ws/config/mission_commands.yaml`. Pure logic and tests: `bringup/fleet_ops.py`, `test/test_fleet_ops.py`.
- rclpy loggers: one call site must not log at two severities (raises ValueError and kills the node); write separate `info`/`warning` calls.
- Nav2 for this chassis: Smac Hybrid-A* Reeds-Shepp (multi-point turns, reverse ≤ 0.2 m/s), RPP with `allow_reversing`, no Spin recovery, real rectangular footprint, turning radius 0.30 m.
- Baud rate for STM32 baseboard is fixed at `115200` bps.
- The `web_video_server` streams HTTP MJPEG on port `8080`.
