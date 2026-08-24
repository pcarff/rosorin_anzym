# AGENTS.md — ROSOrin Ackermann Robot (`anzym_rosorin`)

## Subsystem Architecture
- **Robot Platform**: HiWonder ROSOrin Ackermann Drive AMR.
- **Environment**: ROS 2 Jazzy Jalisco on Jetson Orin Nano / Ubuntu 24.04 LTS.
- **Microcontroller**: STM32 Baseboard communicating via USB Serial (`/dev/ttyACM0`).
- **Sensors**: LD19 LIDAR (`/dev/lidar`, topic `/scan`), Deptrum Aurora 930 3D Depth Camera (`/depth_cam/rgb0/image_raw`).
- **Kinematics**: Ackermann Steering (Linear X throttle, Angular Z steering servo angle in radians).
- **Navigation**: Nav2 stack with TEB Local Planner (`teb_local_planner`).

## Build & Verification Commands
- **Build**: `colcon build --symlink-install`
- **Deploy to Robot**: `./manage_workspace.sh deploy`
- **Check Service**: `./manage_workspace.sh status`
- **Direct Servo Diagnosis**: `./scripts/diagnose_servo.sh`

## Key Constraints
- Steering limits: Servo angles must strictly stay within `[-0.785, 0.785]` radians (~45 degrees).
- Baud rate for STM32 baseboard is fixed at `115200` bps.
- The `web_video_server` streams HTTP MJPEG on port `8080`.
