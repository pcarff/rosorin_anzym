# ROS 2 Lifecycle Node Template

## Overview

This template provides a production-ready ROS 2 C++ lifecycle node with telemetry publishing and failsafe state machine. It is designed to be easily migrated to any ROS 2 project.

## What's Included

| File | Purpose |
|------|---------|
| `package.xml.template` | Package manifest with common dependencies |
| `CMakeLists.txt.template` | CMake build with BUILD_TESTING support |
| `include/your_node/telemetry_publisher.hpp.template` | Telemetry publisher class |
| `src/telemetry_publisher.cpp.template` | Telemetry implementation |
| `include/your_node/failsafe_manager.hpp.template` | Failsafe state machine |
| `src/failsafe_manager.cpp.template` | Failsafe implementation |
| `src/node_main.cpp.template` | Lifecycle node entry point |
| `test/test_telemetry.cpp.template` | gtest for telemetry (11 tests) |
| `test/test_failsafe.cpp.template` | gtest for failsafe (17 tests) |
| `test/test_launch.py.template` | Launch integration test |

## Quick Start

1. Copy this template directory to your `src/` folder
2. Run the migration script or follow the manual steps below
3. Build and test

```bash
# Copy template
cp -r templates/ros2_lifecycle_node src/my_node

# Replace placeholders
find src/my_node -name "*.template" | while read f; do
  mv "$f" "${f%.template}"
done

# Replace YOUR_NODE with your package name
find src/my_node -type f -exec sed -i 's/your_node/my_node/g' {} +
find src/my_node -type f -exec sed -i 's/YourNode/MyNode/g' {} +
find src/my_node -type f -exec sed -i 's/YOUR_MSG_TYPE/your_msg_type/g' {} +

# Rename directories
mv src/my_node/include/your_node src/my_node/include/my_node
```

## Dependencies

- ROS 2 Humble (or later)
- `rclcpp` - ROS 2 C++ client library
- `rclcpp_lifecycle` - Lifecycle node support
- `builtin_interfaces` - Duration/Time types
- `std_msgs` - Standard messages
- `ament_cmake` - ROS 2 CMake build system
- `ament_cmake_gtest` - Google Test integration
- `ament_cmake_pytest` - pytest integration
- `launch_testing_ament_cmake` - Launch testing

## Customization Guide

### Step 1: Replace Message Types

Find all references to `gcs_interfaces` and replace with your custom interface package:

```cpp
// Before
#include "gcs_interfaces/msg/vehicle_baseline_status.hpp"
using VehicleStatus = gcs_interfaces::msg::VehicleBaselineStatus;

// After
#include "my_interfaces/msg/my_telemetry.hpp"
using MyTelemetry = my_interfaces::msg::MyTelemetry;
```

### Step 2: Customize Telemetry Fields

Edit `telemetry_publisher.hpp` to match your message structure:

```cpp
class TelemetryPublisher {
public:
  void updateBattery(float voltage, float current, int remaining);
  void updateLinkQuality(int rssi, float packet_loss);
  // Add your own update methods...
  
private:
  YourMessageType createMessage() const;
  // ...
};
```

### Step 3: Customize Failsafe Conditions

Edit `failsafe_manager.hpp` to define your safety states:

```cpp
enum class FailsafeState {
  NORMAL,
  WARNING,
  HAZARD,
  EMERGENCY
};

// Add your own condition methods
void checkCustomCondition();
```

### Step 4: Adjust Test Assertions

Update the test files to match your message field names and expected values.

## Build and Test

```bash
colcon build --packages-select my_node --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select my_node
```

## Architecture

```
┌─────────────────────────────────────────────┐
│              LifecycleNode                   │
│  ┌─────────────────┐  ┌──────────────────┐  │
│  │ TelemetryPublsher│  │ FailsafeManager  │  │
│  │  - Battery       │  │  - State machine │  │
│  │  - Link quality  │  │  - Conditions    │  │
│  │  - Safety flags  │  │  - Transitions   │  │
│  └────────┬─────────┘  └────────┬─────────┘  │
│           │                     │             │
│           ▼                     ▼             │
│  ┌────────────────────────────────────────┐  │
│  │         Topic Publisher                 │  │
│  │         /telemetry_status               │  │
│  └────────────────────────────────────────┘  │
└─────────────────────────────────────────────┘
```

## License

MIT - Feel free to use in any project.