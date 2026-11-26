# AI Integration Prompt

Use this file as a prompt to an AI assistant to integrate the ROS 2 lifecycle node template into a new project.

---

**Copy everything below this line and paste it to your AI assistant:**

---

I want to integrate the ROS 2 lifecycle node template from `templates/ros2_lifecycle_node/` into a new project. Here are the details:

## Project Information

- **Package name:** `[YOUR_PACKAGE_NAME]` (e.g., `drone_telemetry`)
- **Namespace:** `[YOUR_NAMESPACE]` (e.g., `drone_telemetry`)
- **ROS 2 distro:** `[HUMBLE/IRON/JAZZY]`
- **Custom message package:** `[YOUR_INTERFACE_PACKAGE]` (e.g., `drone_interfaces`)
- **Custom message type:** `[YOUR_MESSAGE_TYPE]` (e.g., `drone_interfaces/msg/DroneStatus`)
- **Topic name:** `[YOUR_TOPIC]` (e.g., `/drone/status`)
- **Node executable name:** `[YOUR_NODE_EXE]` (e.g., `drone_telemetry_exe`)

## What I Need

1. **Copy and rename template files** - Copy all `.template` files from `templates/ros2_lifecycle_node/` to `src/[YOUR_PACKAGE_NAME]/`, removing the `.template` suffix.

2. **Replace placeholders** - In all files:
   - Replace `your_node` with `[YOUR_PACKAGE_NAME]`
   - Replace `YourNode` with `[YOUR_NAMESPACE]` (PascalCase)
   - Replace `gcs_interfaces` with `[YOUR_INTERFACE_PACKAGE]`
   - Replace `VehicleBaselineStatus` with `[YOUR_MESSAGE_TYPE]` (without the package prefix)
   - Rename `include/your_node/` directory to `include/[YOUR_PACKAGE_NAME]/`

3. **Customize message fields** - Update `telemetry_publisher.hpp` and `telemetry_publisher.cpp` to match my message definition. Here is my message:

```
[YOUR_MESSAGE_DEFINITION]
# Example:
# float64 voltage
# float64 current
# uint8  battery_percent
# int32  rssi
# float64 packet_loss
# uint8  safety_flags
# uint8  flight_mode
```

4. **Customize failsafe conditions** - Update `failsafe_manager.hpp` and `failsafe_manager.cpp` with these conditions:

```
[YOUR_FAILSAFE_CONDITIONS]
# Example:
# - Battery < 20% → WARNING
# - Battery < 10% → EMERGENCY
# - GPS signal lost → WARNING
# - Motor overtemperature → HAZARD
```

5. **Update tests** - Update `test/test_telemetry.cpp` and `test/test_failsafe.cpp` to match the new field names and conditions.

6. **Update CMakeLists.txt** - Replace `gcs_interfaces` with `[YOUR_INTERFACE_PACKAGE]` in all `find_package` and `ament_target_dependencies` calls.

7. **Update package.xml** - Replace the `gcs_interfaces` depend with `[YOUR_INTERFACE_PACKAGE]`.

8. **Build and verify** - Show me the commands to build and test, and help fix any compilation errors.

## Template Location

The template files are at: `templates/ros2_lifecycle_node/`

## File Structure After Migration

```
src/[YOUR_PACKAGE_NAME]/
├── package.xml
├── CMakeLists.txt
├── include/[YOUR_PACKAGE_NAME]/
│   ├── telemetry_publisher.hpp
│   └── failsafe_manager.hpp
├── src/
│   ├── telemetry_publisher.cpp
│   ├── failsafe_manager.cpp
│   └── node_main.cpp
└── test/
    ├── test_telemetry.cpp
    ├── test_failsafe.cpp
    └── test_launch.py
```

---

**End of prompt.**

## Tips for Best Results

1. Fill in ALL bracketed placeholders before pasting to the AI.
2. Include your complete message definition so the AI can generate correct field accessors.
3. If your message uses nested types (e.g., `BatteryStatus battery`), mention this explicitly.
4. After the AI generates the code, always run `colcon build` and `colcon test` to verify.
5. If build errors occur, paste the full error output back to the AI for fixes.