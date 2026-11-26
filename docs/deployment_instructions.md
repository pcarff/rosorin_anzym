# Vehicle Core Deployment Instructions

## Overview

This document describes how to build, test, and deploy the `vehicle_core` package to the ROS Orin robot.

## Package Structure

```
src/robot_nodes/vehicle_core/
├── include/vehicle_core/
│   ├── telemetry_publisher.hpp    # Telemetry message publisher
│   └── failsafe_manager.hpp       # Failsafe state machine
├── src/
│   ├── telemetry_publisher.cpp    # Telemetry implementation
│   ├── failsafe_manager.cpp       # Failsafe implementation
│   └── telemetry_node_main.cpp    # Lifecycle node entry point
├── test/
│   ├── test_telemetry_node.cpp    # gtest: Telemetry serialization (11 tests)
│   ├── test_failsafe_state_machine.cpp  # gtest: State machine (17 tests)
│   └── test_telemetry_launch.py   # pytest: Launch integration
├── CMakeLists.txt
└── package.xml
```

## Prerequisites

- ROS 2 Humble
- `gcs_interfaces` package (message definitions) built and sourced
- colcon build tools

## Building

```bash
# Source ROS 2
source /opt/ros/humble/setup.bash

# Build with testing enabled
colcon build --packages-select vehicle_core --cmake-args -DBUILD_TESTING=ON

# Source the installation
source install/setup.bash
```

## Running Tests

```bash
# Run all tests
colcon test --packages-select vehicle_core

# View test results
cat build/vehicle_core/test_results/vehicle_core/*.xml
```

### Test Coverage

| Test Suite | Tests | Status |
|------------|-------|--------|
| test_telemetry_node | 11 | PASS |
| test_failsafe_state_machine | 17 | PASS |
| test_telemetry_launch | 0 (stub) | PASS |

## Deployment to Robot

### 1. Sync Code to Robot

```bash
# From the development machine
./sync_to_robot.sh
```

### 2. Build on Robot

```bash
ssh robot@<robot-ip>

# On the robot
cd ~/rosorin
source /opt/ros/humble/setup.bash
colcon build --packages-select vehicle_core --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
```

### 3. Run Tests on Robot

```bash
colcon test --packages-select vehicle_core
```

### 4. Start Telemetry Node

```bash
# Direct execution
ros2 run vehicle_core telemetry_node

# Or via launch (if integrated into bringup)
ros2 launch bringup bringup.launch.py
```

## Node Configuration

### Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| publish_rate | double | 1.0 | Hz for telemetry publishing |
| node_name | string | "telemetry_node" | Node name |

### Topics

| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| /vehicle_baseline_status | gcs_interfaces/msg/VehicleBaselineStatus | Publish | Telemetry data |

## Failsafe States

| State | Priority | Trigger | Recovery |
|-------|----------|---------|----------|
| NORMAL | 0 | Default | N/A |
| WARNING | 1 | Battery low, GPS lost, IMU anomaly | Clear fault |
| HAZARD | 2 | Link timeout, geofence breach, motor fault | Clear fault |
| EMERGENCY | 3 | Battery critical | Manual reset |

## Troubleshooting

### Build Fails

- Ensure `gcs_interfaces` is built first: `colcon build --packages-select gcs_interfaces`
- Check that `BUILD_TESTING=ON` is passed to cmake

### Tests Fail

- Run with verbose output: `colcon test --packages-select vehicle_core --ctest-args --output-on-failure`
- Check test results: `cat build/vehicle_core/test_results/vehicle_core/*.xml`

### Node Won't Start

- Verify `gcs_interfaces` is sourced
- Check ROS 2 domain match: `export ROS_DOMAIN_ID=<same-value>`

## Task Progress

- [x] Create vehicle_core/package.xml
- [x] Create vehicle_core/CMakeLists.txt with BUILD_TESTING
- [x] Create telemetry_publisher.hpp
- [x] Create telemetry_publisher.cpp (all fixes applied)
- [x] Fix failsafe_manager.hpp (accept LifecycleNode shared_ptr)
- [x] Fix failsafe_manager.cpp (update constructor signature)
- [x] Fix telemetry_node_main.cpp (transition graph API)
- [x] Fix test_telemetry_node.cpp (BatteryNegativeCurrent assertion)
- [x] Fix test_failsafe_state_machine.cpp (TearDownTestSuite)
- [x] Fix launch test - use add_launch_test
- [x] All 28 gtest tests pass
- [x] PHASE 3: Deployment instructions document
- [ ] PHASE 4: Test status report schema