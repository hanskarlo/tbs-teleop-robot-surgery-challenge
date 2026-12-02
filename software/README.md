# ROS 2 Control & Teleoperation Software

This directory contains the ROS 2 Humble packages for RCM-constrained teleoperation of the Franka Research 3 (FR3) and differential actuation of the ESP32 dual-servo surgical grasper.

## Packages

| Package | Build Type | Role | Documentation |
| :--- | :--- | :--- | :--- |
| `phantom_panda_teleop` | `ament_cmake` (C++17) | RCM kinematics & recovery node, 1 kHz `ros2_control` velocity limiter, MoveIt Servo config, simulation nodes, CSV logger, and URDF/SRDF xacros | [README](phantom_panda_teleop/README.md) |
| `geomagic_esp32_grasper_bridge` | `ament_python` (Python 3) | Button-2 clutch-relative stylus-to-grasper yaw & opening mapper, serial bridge, and keyboard utility | [README](geomagic_esp32_grasper_bridge/README.md) |

## External Dependencies

Before building, ensure ROS 2 Humble and the external packages listed in [`../repos.yaml`](../repos.yaml) are available in your workspace or underlay:

- **`franka_ros2`** (`humble` branch): Provides `franka_description`, `franka_msgs`, `franka_fr3_moveit_config`, and `franka_robot_state_broadcaster`.
- **`geomagic_touch_x`** ([`hanskarlo/geomagic_touch_x_ros2`](https://github.com/hanskarlo/geomagic_touch_x_ros2.git), `main` branch): Fork of the 3D Systems Touch driver adding `/geomagic_touch_x/joy` stylus button publishing (requires OpenHaptics SDK).
- **ROS 2 / MoveIt 2 system packages** (installed via `rosdep`): `moveit_servo`, `moveit_ros_move_group`, `ros2_control`, `controller_manager`, `realtime_tools`, `xacro`, `python3-serial`, etc.

## Building & Testing

### Option A: Inside a Standard Colcon Workspace
```bash
# Assuming external repos from ../repos.yaml are imported into <ws>/src
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

### Option B: Directly from Repository Root (with Underlay Sourced)
Because packages sit directly under `software/` (no nested `src/`), you can build in place from the repository root:

```bash
source /opt/ros/humble/setup.bash
source <underlay_ws>/install/setup.bash
colcon build --base-paths software --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

### Running Unit Tests
- `phantom_panda_teleop` includes 5 GoogleTest suites covering RCM geometry, recovery, haptic mapping, real-time mapping, and joint velocity rate limiting.
- `geomagic_esp32_grasper_bridge` includes 3 pytest suites covering orientation extraction, position mapping, and differential gripper geometry.

```bash
colcon test --base-paths software --packages-select phantom_panda_teleop geomagic_esp32_grasper_bridge
colcon test-result --verbose
```

## Key Launch Entrypoints

| Launch File | Purpose |
| :--- | :--- |
| `phantom_panda_teleop/launch/rcm_sim.launch.py` | Full fake-hardware FR3 + MoveIt Servo + simulated haptic + RViz RCM overlay |
| `phantom_panda_teleop/launch/rcm_real.launch.py` | Physical FR3 + Touch X + optional ESP32 grasper bridge (`enable_grasper_bridge:=true`) |
| `phantom_panda_teleop/launch/biorob_moveit.launch.py` | Robot description, `ros2_control`, and RViz startup |
| `phantom_panda_teleop/launch/servo.launch.py` | MoveIt 2 Servo + `servo_trajectory_accumulator_node` |
| `phantom_panda_teleop/launch/teleop.launch.py` | `phantom_panda_teleop_node` + `geomagic_touch_x` driver |
| `phantom_panda_teleop/launch/teleop_csv_logger.launch.py` | High-rate CSV logger for joint states, flange pose, RCM residual, and haptic wrench |
| `geomagic_esp32_grasper_bridge/launch/bridge.launch.py` | Standalone ESP32 serial grasper bridge node |
