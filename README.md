# BioRob 2026 Dexterous Surgical Teleoperation System

[![License](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
[![ROS 2](https://img.shields.io/badge/ROS_2-Humble-22314E.svg)](https://docs.ros.org/en/humble/)

Monolithic software, firmware, and hardware repository for the **BioRob 2026 Challenge: Dexterous Manipulation for Robotic Surgery**, developed by the **Telerobotic and Biorobotic Systems (TBS) Group** at the University of Alberta (Edmonton, Canada).

The system enables unilateral haptic teleoperation of a 7-DoF **Franka Emika Research 3 (FR3)** manipulator carrying a custom 600 mm laparoscopic differential-servo grasper to perform peg-transfer manipulation inside a constrained surgical trainer box under **Remote Center of Motion (RCM)** constraints.

---

## System Overview & Architecture

```mermaid
flowchart LR
    subgraph Master["Master Interface"]
        Omni["3D Systems Touch / Phantom Omni<br/>(OpenHaptics)"]
        Driver["geomagic_touch_x<br/>(ROS 2 Driver Fork)"]
        Omni --> Driver
    end

    subgraph Control["ROS 2 Teleoperation & RCM Control (software/)"]
        Teleop["phantom_panda_teleop_node<br/>(200 Hz RCM Geometry, Recovery & Clutch FSM)"]
        Servo["MoveIt 2 Servo<br/>(Differential IK & Safety Checks)"]
        Accum["servo_trajectory_accumulator_node<br/>(100 Hz Trajectory Bridge)"]
        RT["RealtimeServoVelocityController<br/>(1 kHz ros2_control Rate/Jerk Limiter)"]
        Bridge["geomagic_esp32_grasper_bridge<br/>(Clutch-Relative Yaw & Jaw Mapping)"]

        Driver -->|"/geomagic_touch_x/pose, twist, joy"| Teleop
        Teleop -->|"/servo_node/delta_twist_cmds"| Servo
        Servo --> Accum --> RT
        Teleop -->|"~/gripper_haptic_pose (Btn 2)"| Bridge
        Driver -->|"/geomagic_touch_x/joy"| Bridge
    end

    subgraph Slave["Robot & End-Effector Hardware"]
        FR3["Franka Research 3 (FR3)<br/>(FCI / Fake Hardware)"]
        ESP["Waveshare ESP32 Servo Driver<br/>(dual_servo_grasper.ino)"]
        Servos["2x STS3215 Bus Servos (IDs 1 & 5)<br/>Differential da Vinci-Style Grasper"]

        RT -->|"1 kHz Joint Velocities"| FR3
        Bridge <-->|"USB Serial 115200 baud<br/>(pose cmds & 20 Hz ENCODER)"| ESP
        ESP <-->|"1 Mbaud Half-Duplex UART"| Servos
    end
```

### Core Capabilities
- **Enforced RCM Kinematics & Recovery:** Projects clutch-relative stylus targets into a feasible trocar cone and insertion interval, reconstructing an RCM-valid flange pose (`fr3_link8`) while monitoring real-time shaft-line residual error and executing bounded lateral recovery if deflection or tracking error occurs.
- **1 kHz Real-Time Safety Conditioning:** Combines MoveIt 2 Servo differential IK with `RealtimeServoVelocityController` inside `ros2_control` to enforce libfranka-safe acceleration and jerk limits at 1 kHz.
- **Differential Two-Servo Grasper:** Maps stylus clutch motion (`Button 2`) over USB serial to an ESP32 controller driving two STS3215 servos (`servo 1 = yaw - opening/2`, `servo 5 = yaw + opening/2`) with hard ±80° logical safety limits and 20 Hz absolute encoder telemetry.
- **Simulation & Telemetry:** Includes a standalone fake-hardware RViz simulation (`rcm_sim.launch.py`) with a simulated haptic source (`sim_haptic_node`), articulated grasper visualization (`sim_grasper_visualizer_node`), and high-rate CSV trial logging (`teleop_csv_logger_node`).

---

## Repository Structure

| Path | Description | Details |
| :--- | :--- | :--- |
| [`software/`](software/README.md) | ROS 2 Humble packages (`phantom_panda_teleop`, `geomagic_esp32_grasper_bridge`) | [software/README.md](software/README.md) |
| [`firmware/`](firmware/README.md) | ESP32 dual-servo grasper firmware (`dual_servo_grasper.ino`) | [firmware/README.md](firmware/README.md) |
| [`hardware/`](hardware/README.md) | Placeholder structure for mechanical CAD, meshes, and BOM (upcoming) | [hardware/README.md](hardware/README.md) |
| [`docs/`](docs/) | Technical derivations, tuning guides, tool specs, and driver notes | [RCM Formulation](docs/rcm_constraint_formulation.md) |
| [`repos.yaml`](repos.yaml) | `vcstool` manifest for external ROS 2 repositories | [repos.yaml](repos.yaml) |
| [`LICENSE`](LICENSE) | Apache License 2.0 | [LICENSE](LICENSE) |

---

## Hardware & Software Stack

| Layer | Component | Notes |
| :--- | :--- | :--- |
| **Manipulator** | Franka Emika Research 3 (FR3) | 7-DoF arm controlled via FCI (`franka_ros2`, `humble`) |
| **Master Device** | 3D Systems Touch / Phantom Omni | Interfaced via [`geomagic_touch_x_ros2`](https://github.com/hanskarlo/geomagic_touch_x_ros2.git) fork (adds `~/joy` button publishing) |
| **Grasper MCU** | Waveshare Servo Driver with ESP32 | USB-C serial (`115200` baud), onboard 128×32 OLED (`0x3C`) |
| **Grasper Actuators** | 2× Feetech STS3215 Bus Servos | Configured as ID `1` and ID `5` on 1 Mbps half-duplex bus |
| **Middleware** | ROS 2 Humble | `MoveIt 2 Servo`, `ros2_control`, `Eigen3`, `rclcpp`, `rclpy` |

---

## Quickstart

### 1. Create Workspace & Import External Dependencies

External dependencies (`franka_ros2` and our `geomagic_touch_x_ros2` fork) are managed via [`repos.yaml`](repos.yaml) rather than vendored in this repository.

```bash
# 1. Create a ROS 2 colcon workspace and link this repository's software/ folder
mkdir -p ~/biorob_ws/src
cd ~/biorob_ws/src
git clone git@github.com:hanskarlo/tbs-teleop-robot-surgery-challenge.git
vcs import . < tbs-teleop-robot-surgery-challenge/repos.yaml
```

*(Alternatively, to build directly inside this repository without an outer workspace, import `repos.yaml` into a sibling directory or pass `--base-paths software` to `colcon build` once external packages are sourced.)*

### 2. Install ROS Dependencies & Build

```bash
cd ~/biorob_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y

colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

If external dependencies (`franka_ros2`, `geomagic_touch_x`) are already built and sourced in an underlay workspace, you can build directly from the root of this repository without nested `src/src` directories:

```bash
source /opt/ros/humble/setup.bash
source <underlay_ws>/install/setup.bash
colcon build --base-paths software --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

### 3. Run in Simulation (No Hardware Required)

Launch the fake-hardware FR3, MoveIt Servo, simulated haptic source, and RViz RCM visualization:

```bash
ros2 launch phantom_panda_teleop rcm_sim.launch.py
```

Engage the simulated clutch to test RCM-constrained motion:

```bash
ros2 service call /sim_haptic/set_clutch std_srvs/srv/SetBool "{data: true}"
```

### 4. Run on Physical Hardware (FR3 + Touch + ESP32 Grasper)

Flash [`firmware/dual_servo_grasper/dual_servo_grasper.ino`](firmware/dual_servo_grasper/dual_servo_grasper.ino) and perform mechanical zero calibration per [`firmware/README.md`](firmware/README.md). Then align the 545 mm shaft marker with the trocar and launch:

```bash
ros2 launch phantom_panda_teleop rcm_real.launch.py \
  robot_ip:=<ROBOT_IP> \
  device_name:="BioRob Haptic Device" \
  enable_grasper_bridge:=true \
  grasper_serial_port:=/dev/serial/by-id/<ESP32_DEVICE>
```

### 5. Run Unit Tests

```bash
colcon test --base-paths software --packages-select phantom_panda_teleop geomagic_esp32_grasper_bridge
colcon test-result --verbose
```

---

## Documentation

- [RCM Constraint Formulation & Math](docs/rcm_constraint_formulation.md)
- [Teleoperation Operator & Launch Guide](docs/teleop_guide.md)
- [Custom End-Effector Tool Summary](docs/custom_end_effector_tool.md)
- [Omni-to-Panda Velocity & Sensitivity Tuning](docs/velocity_tuning.md)
- [Geomagic Touch X Driver Modifications (Phase 1)](docs/walkthrough_phase1.md)
- [Software Packages Reference](software/README.md)
- [Embedded Grasper Firmware Reference](firmware/README.md)
- [Mechanical Hardware & CAD Guide](hardware/README.md)

---

## License

This project is licensed under the **Apache License 2.0** — see the [LICENSE](LICENSE) file for details.

Copyright © 2026 Telerobotic and Biorobotic Systems Group, University of Alberta.

## Citation

If you use this software or hardware architecture in academic work, please cite:

```bibtex
@misc{tbs2026biorob_teleop,
  title        = {Dexterous Surgical Teleoperation System under Remote Center of Motion Constraints},
  author       = {{Telerobotic and Biorobotic Systems Group, University of Alberta}},
  year         = {2026},
  howpublished = {\url{https://github.com/hanskarlo/tbs-teleop-robot-surgery-challenge}}
}
```
