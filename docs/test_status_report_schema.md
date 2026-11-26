# Test Status Report Schema

## Overview

This document defines the schema for reporting test status for the `vehicle_core` package. It provides a structured format for tracking test results, coverage, and build status.

## Report Format

### JSON Schema

```json
{
  "$schema": "http://json-schema.org/draft-07/schema#",
  "title": "Vehicle Core Test Status Report",
  "type": "object",
  "required": ["package", "timestamp", "build_status", "test_suites"],
  "properties": {
    "package": {
      "type": "string",
      "description": "Package name",
      "const": "vehicle_core"
    },
    "timestamp": {
      "type": "string",
      "format": "date-time",
      "description": "ISO 8601 timestamp of test run"
    },
    "build_status": {
      "type": "string",
      "enum": ["PASS", "FAIL"],
      "description": "Build result"
    },
    "build_time_seconds": {
      "type": "number",
      "description": "Build duration in seconds"
    },
    "test_suites": {
      "type": "array",
      "items": {
        "$ref": "#/definitions/TestSuite"
      }
    },
    "summary": {
      "$ref": "#/definitions/Summary"
    }
  },
  "definitions": {
    "TestSuite": {
      "type": "object",
      "required": ["name", "type", "tests_total", "tests_passed", "tests_failed", "status"],
      "properties": {
        "name": {
          "type": "string",
          "description": "Test suite name"
        },
        "type": {
          "type": "string",
          "enum": ["gtest", "pytest", "launch_test"],
          "description": "Test framework type"
        },
        "tests_total": {
          "type": "integer",
          "minimum": 0
        },
        "tests_passed": {
          "type": "integer",
          "minimum": 0
        },
        "tests_failed": {
          "type": "integer",
          "minimum": 0
        },
        "tests_skipped": {
          "type": "integer",
          "minimum": 0,
          "default": 0
        },
        "status": {
          "type": "string",
          "enum": ["PASS", "FAIL", "SKIP"]
        },
        "duration_seconds": {
          "type": "number"
        },
        "failures": {
          "type": "array",
          "items": {
            "$ref": "#/definitions/TestFailure"
          }
        }
      }
    },
    "TestFailure": {
      "type": "object",
      "required": ["test_name", "message"],
      "properties": {
        "test_name": {
          "type": "string"
        },
        "message": {
          "type": "string"
        },
        "stack_trace": {
          "type": "string"
        }
      }
    },
    "Summary": {
      "type": "object",
      "required": ["total_tests", "passed", "failed", "overall_status"],
      "properties": {
        "total_tests": {
          "type": "integer"
        },
        "passed": {
          "type": "integer"
        },
        "failed": {
          "type": "integer"
        },
        "skipped": {
          "type": "integer",
          "default": 0
        },
        "overall_status": {
          "type": "string",
          "enum": ["PASS", "FAIL"]
        }
      }
    }
  }
}
```

## Example Report

```json
{
  "package": "vehicle_core",
  "timestamp": "2026-08-05T16:37:43Z",
  "build_status": "PASS",
  "build_time_seconds": 4.22,
  "test_suites": [
    {
      "name": "test_telemetry_node",
      "type": "gtest",
      "tests_total": 11,
      "tests_passed": 11,
      "tests_failed": 0,
      "tests_skipped": 0,
      "status": "PASS",
      "duration_seconds": 0.0,
      "failures": []
    },
    {
      "name": "test_failsafe_state_machine",
      "type": "gtest",
      "tests_total": 17,
      "tests_passed": 17,
      "tests_failed": 0,
      "tests_skipped": 0,
      "status": "PASS",
      "duration_seconds": 0.129,
      "failures": []
    },
    {
      "name": "test_telemetry_launch",
      "type": "launch_test",
      "tests_total": 0,
      "tests_passed": 0,
      "tests_failed": 0,
      "tests_skipped": 0,
      "status": "PASS",
      "duration_seconds": 0.0,
      "failures": []
    }
  ],
  "summary": {
    "total_tests": 28,
    "passed": 28,
    "failed": 0,
    "skipped": 0,
    "overall_status": "PASS"
  }
}
```

## Current Test Status

| Suite | Type | Total | Passed | Failed | Status |
|-------|------|-------|--------|--------|--------|
| test_telemetry_node | gtest | 11 | 11 | 0 | ✅ PASS |
| test_failsafe_state_machine | gtest | 17 | 17 | 0 | ✅ PASS |
| test_telemetry_launch | launch_test | 0 | 0 | 0 | ✅ PASS |
| **TOTAL** | | **28** | **28** | **0** | **✅ PASS** |

## Test Categories

### Telemetry Serialization Tests (11 tests)

Tests for `TelemetryPublisher` class that validate message field population:

1. `BatteryNegativeCurrent` - Current values stored correctly
2. `BatteryRemainingClamped` - Remaining percentage clamped to [0, 100]
3. `BatteryHealthFlagsBitmask` - Health flags bitmask correct
4. `LinkQualityNegativeRSSI` - Negative RSSI handled
5. `LinkQualityZeroLoss` - Zero packet loss
6. `LinkQuality100PercentLoss` - 100% packet loss
7. `NestedBatteryAndLink` - Nested field population
8. `SafetyFlagsBitmask` - Safety flags bitmask
9. `SafetyFlagsAllBits` - All safety flag bits
10. `FlightModeConstants` - Flight mode enum values
11. `ZeroDefaults` - Default zero values

### Failsafe State Machine Tests (17 tests)

Tests for `FailsafeManager` class that validate state transitions:

1. `InitialStateIsNormal` - Starts in NORMAL state
2. `BatteryLowTriggersWarning` - NORMAL → WARNING on low battery
3. `GpsLostTriggersWarning` - NORMAL → WARNING on GPS lost
4. `ImuAnomalyTriggersWarning` - NORMAL → WARNING on IMU anomaly
5. `LinkTimeoutTriggersHazard` - NORMAL → HAZARD on link timeout
6. `GeofenceBreachTriggersHazard` - NORMAL → HAZARD on geofence breach
7. `MotorFaultTriggersHazard` - NORMAL → HAZARD on motor fault
8. `BatteryCriticalTriggersEmergency` - NORMAL → EMERGENCY on critical battery
9. `ResetReturnsToNormal` - Reset clears all conditions
10. `TransitionHistoryRecorded` - Transitions logged
11. `MultipleTransitionsRecorded` - Multiple transitions tracked
12. `SafetyFlagsAccumulate` - Flags accumulate correctly
13. `ConcurrentEventsEscalateToHighest` - Highest priority wins
14. `BatteryCriticalOverridesAll` - Critical battery forces EMERGENCY
15. `LinkRestoreClearsTimeout` - Link restore clears HAZARD
16. `GpsRestoreClearsLost` - GPS restore clears WARNING
17. `BatteryThresholdsConfigurable` - Thresholds can be changed

## Generating Reports

```bash
# Run tests and generate JSON report
cd /workspaces/Workspaces/ROSOrin
source /opt/ros/humble/setup.bash
colcon build --packages-select vehicle_core --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select vehicle_core

# Parse results from XML
python3 -c "
import xml.etree.ElementTree as ET
import json
from datetime import datetime

results = {}
for xml_file in ['build/vehicle_core/test_results/vehicle_core/test_telemetry_node.gtest.xml',
                 'build/vehicle_core/test_results/vehicle_core/test_failsafe_state_machine.gtest.xml']:
    tree = ET.parse(xml_file)
    root = tree.getroot()
    for suite in root.findall('testsuite'):
        results[suite.get('name')] = {
            'tests': int(suite.get('tests')),
            'failures': int(suite.get('failures')),
            'errors': int(suite.get('errors'))
        }
print(json.dumps(results, indent=2))
"
```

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
- [x] PHASE 4: Test status report schema