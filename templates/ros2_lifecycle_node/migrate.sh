#!/bin/bash
# migrate.sh - Migrate ROS 2 lifecycle node template to a new package
#
# Usage: ./migrate.sh <package_name> <interface_package> <message_type>
#
# Example:
#   ./migrate.sh drone_telemetry drone_interfaces DroneStatus

set -e

# ─── Arguments ───────────────────────────────────────────────────────
PACKAGE_NAME="${1:-your_node}"
INTERFACE_PACKAGE="${2:-gcs_interfaces}"
MESSAGE_TYPE="${3:-VehicleBaselineStatus}"
TARGET_DIR="${4:-src/${PACKAGE_NAME}}"

echo "=== ROS 2 Lifecycle Node Template Migration ==="
echo "Package name:       ${PACKAGE_NAME}"
echo "Interface package:  ${INTERFACE_PACKAGE}"
echo "Message type:       ${MESSAGE_TYPE}"
echo "Target directory:   ${TARGET_DIR}"
echo ""

# ─── Validate ────────────────────────────────────────────────────────
if [ -d "${TARGET_DIR}" ]; then
    echo "ERROR: Target directory ${TARGET_DIR} already exists."
    exit 1
fi

TEMPLATE_DIR="$(cd "$(dirname "$0")" && pwd)"

# ─── Create directory structure ──────────────────────────────────────
mkdir -p "${TARGET_DIR}/include/${PACKAGE_NAME}"
mkdir -p "${TARGET_DIR}/src"
mkdir -p "${TARGET_DIR}/test"

echo "[1/6] Created directory structure"

# ─── Copy and transform files ────────────────────────────────────────
copy_and_replace() {
    local src="$1"
    local dst="$2"
    cp "${TEMPLATE_DIR}/${src}" "${TARGET_DIR}/${dst}"
    # Remove .template suffix from content comments
    sed -i "s/\.template//g" "${TARGET_DIR}/${dst}"
    # Replace placeholders
    sed -i "s/your_node/${PACKAGE_NAME}/g" "${TARGET_DIR}/${dst}"
    sed -i "s/gcs_interfaces/${INTERFACE_PACKAGE}/g" "${TARGET_DIR}/${dst}"
    sed -i "s/VehicleBaselineStatus/${MESSAGE_TYPE}/g" "${TARGET_DIR}/${dst}"
}

copy_and_replace "package.xml.template" "package.xml"
copy_and_replace "CMakeLists.txt.template" "CMakeLists.txt"
copy_and_replace "include/your_node/telemetry_publisher.hpp.template" "include/${PACKAGE_NAME}/telemetry_publisher.hpp"
copy_and_replace "src/telemetry_publisher.cpp.template" "src/telemetry_publisher.cpp"
copy_and_replace "include/your_node/failsafe_manager.hpp.template" "include/${PACKAGE_NAME}/failsafe_manager.hpp"
copy_and_replace "src/failsafe_manager.cpp.template" "src/failsafe_manager.cpp"
copy_and_replace "src/node_main.cpp.template" "src/node_main.cpp"
copy_and_replace "test/test_telemetry.cpp.template" "test/test_telemetry.cpp"
copy_and_replace "test/test_failsafe.cpp.template" "test/test_failsafe.cpp"
copy_and_replace "test/test_launch.py.template" "test/test_launch.py"

echo "[2/6] Copied and transformed template files"

# ─── Fix include paths in .cpp files ─────────────────────────────────
sed -i "s|#include \"your_node/|#include \"${PACKAGE_NAME}/|g" "${TARGET_DIR}/src/telemetry_publisher.cpp"
sed -i "s|#include \"your_node/|#include \"${PACKAGE_NAME}/|g" "${TARGET_DIR}/src/failsafe_manager.cpp"
sed -i "s|#include \"your_node/|#include \"${PACKAGE_NAME}/|g" "${TARGET_DIR}/src/node_main.cpp"
sed -i "s|#include \"your_node/|#include \"${PACKAGE_NAME}/|g" "${TARGET_DIR}/test/test_telemetry.cpp"
sed -i "s|#include \"your_node/|#include \"${PACKAGE_NAME}/|g" "${TARGET_DIR}/test/test_failsafe.cpp"

echo "[3/6] Fixed include paths"

# ─── Fix namespace in test files ─────────────────────────────────────
# The namespace is already replaced by the generic sed above

echo "[4/6] Fixed namespaces"

# ─── Generate summary ────────────────────────────────────────────────
echo ""
echo "[5/6] Migration complete!"
echo ""
echo "=== Next Steps ==="
echo ""
echo "1. Review and customize these files:"
echo "   - ${TARGET_DIR}/include/${PACKAGE_NAME}/telemetry_publisher.hpp"
echo "     Update member variables to match your ${MESSAGE_TYPE} message"
echo "   - ${TARGET_DIR}/src/telemetry_publisher.cpp"
echo "     Update createMessage() field assignments"
echo "   - ${TARGET_DIR}/include/${PACKAGE_NAME}/failsafe_manager.hpp"
echo "     Update Config thresholds and condition flags"
echo "   - ${TARGET_DIR}/test/test_telemetry.cpp"
echo "     Update assertions to match your message fields"
echo ""
echo "2. Build:"
echo "   colcon build --packages-select ${PACKAGE_NAME} --cmake-args -DBUILD_TESTING=ON"
echo ""
echo "3. Test:"
echo "   source install/setup.bash"
echo "   colcon test --packages-select ${PACKAGE_NAME}"
echo ""
echo "4. Run:"
echo "   ros2 run ${PACKAGE_NAME} node_main"
echo ""
echo "[6/6] Done!"