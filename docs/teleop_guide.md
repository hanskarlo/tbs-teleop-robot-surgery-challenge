# BioRob 2026: Teleoperation System User Guide

This guide provides step-by-step instructions on how to build, launch, calibrate, and operate the unilateral teleoperation system using the **3D Systems Touch (Phantom Omni)** haptic device to command the **Franka Emika Research 3 (Panda/FR3)** robot.

---

## 🦾 System Architecture Overview

The system consists of three main hardware/software components:
1. **Master Device:** 3D Systems Touch device connected via Ethernet, running the `geomagic_touch_x_ros2` driver. It broadcasts its stylus tip poses via TF (`touch_x_base` → `touch_x_ee`) and button clicks via a `Joy` topic.
2. **Teleoperation Mapping Node:** The `phantom_panda_teleop_node` reads direct haptic pose/twist snapshots, applies a radial deadband and minimum-phase first-order filtering, constructs a scaled Cartesian tool-tip target, projects it into the feasible **Remote Center of Motion (RCM)** workspace, derives a coupled flange pose, and sends Cartesian twist commands.
3. **Slave Robot:** The Franka Emika FR3 robot running `franka_ros2` and `moveit_servo` to process real-time Cartesian velocity commands at **100Hz+** while ensuring kinematic safety.

```
[ Master Device ]                              [ Teleop Mapping Node ]                         [ Slave Robot ]
3D Systems Touch  -->  tf2 transforms  -->  Filters -> RCM Constraint Logic  -->  TwistStamped  -->  MoveIt 2 Servo  -->  Franka Arm
(Stylus Buttons)  -->  /geomagic_touch_x/joy                                                    /servo_node/...
```

---

## 📋 Prerequisites & Hardware Setup

1. **Haptic Device Connection:** Connect the 3D Systems Touch device to the control computer via Ethernet.
2. **Network Setup:** Ensure your wired connection is configured for link-local networking:
   * **IPv4 Method:** `Link-Local Only`
   * **IPv6 Method:** `Link-Local Only`
3. **Conda Deactivation:** Ensure that no Miniconda/Conda environment is active in your terminal shell, as it conflicts with ROS 2 system Python libraries:
   ```bash
   if [ ! -z "$CONDA_DEFAULT_ENV" ]; then
       conda deactivate
   fi
   ```

---

## 🛠️ Workspace Build Instructions

The system relies on two workspace folders:
* `~/franka_ros2_ws` (Robot drivers & MoveIt config)
* `~/hans_ws` (Haptic drivers & Teleoperation node)

To build both workspaces:

```bash
# 1. Build the Franka ROS 2 workspace
cd ~/franka_ros2_ws
colcon build --symlink-install

# 2. Build the Teleoperation workspace
cd ~/hans_ws
colcon build --symlink-install
```

---

## 🚀 Step-by-Step Execution Guide

### RCM verification in RViz with fake hardware

For the current 250 mm placeholder shaft, 8 mm tip, 30 mm horizontal trocar ring,
fake FR3, simulated haptic input, MoveIt Servo, and RViz overlay, use:

```bash
cd ~/hans_ws
source /opt/ros/humble/setup.bash
source ../franka_ros2_ws/install/setup.bash
source install/setup.bash
ros2 launch phantom_panda_teleop rcm_sim.launch.py
```

The fake-hardware controllers are intentionally isolated under
`/rcm_sim_control/controller_manager`. Check them with:

```bash
ros2 control list_controllers \
  --controller-manager /rcm_sim_control/controller_manager
```

The simulation uses a 550 mm total shaft: 540 mm main shaft plus a 10 mm articulated
grasper shaft. It starts with a 50 mm insertion depth; the fake arm starts with its flange
at 670 mm in `fr3_link0`, so the fixed RCM is at `(0.306890567, 0, 0.18)` m, 490 mm down
the shaft. The launch begins in `CLUTCHED`; there is no registration or initial jog stage.
The ring turns green when the measured shaft-line miss is at or below 2 mm and red above
that value.
The exact error is published on `/phantom_panda_teleop_node/rcm_error`.

For the physical FR3 and physical Touch, use the dedicated launch:

```bash
ros2 launch phantom_panda_teleop rcm_real.launch.py \
  robot_ip:=<ROBOT_IP> device_name:="BioRob Haptic Device"
```

The ESP32 grasper bridge is opt-in because opening the device can reset and command
the physical tool. After unloaded mechanical calibration, enable it with a stable
serial path:

```bash
ros2 launch phantom_panda_teleop rcm_real.launch.py \
  robot_ip:=<ROBOT_IP> device_name:="BioRob Haptic Device" \
  enable_grasper_bridge:=true \
  grasper_serial_port:=/dev/serial/by-id/<ESP32_DEVICE>
```

The integrated bridge accepts the teleop node's post-registration jaw state, not
the raw rear-button stream, so the RCM registration press cannot command a jaw
motion. It uses conservative defaults: 0.5 yaw gain, +/-30 degree yaw, 45 degree
jaw opening, and 25 Hz changed-target serial commands.

The physical launch captures and then locks its fixed RCM from the manually aligned shaft.
It models a 600 mm tool with a visible shaft marker 545 mm from `fr3_link8`, leaving 55 mm
of distal tip past the trocar. Before launch, manually align that marker to the trocar and
release all controls. The launch starts in `REGISTRATION`, waits for stationary feedback,
computes `p_rcm = p_flange + 0.545 z_flange`, then transitions to `CLUTCHED` with that point
locked for the remainder of the session. The first clutch activation is rejected if the
marker-distance or RCM-line check fails; re-clutching retains the current insertion depth.
The Franka Hand model and driver are not loaded; the placeholder shaft attaches directly to
`fr3_link8`.

To run the complete teleoperation pipeline, open **three separate terminals** and run the following commands sequentially.

### Step 1: Start the Robot Driver / Simulator
This node starts the robot's hardware interface (or mock simulator) and loads the necessary controllers.

* **Option A: Simulation (Fake Hardware / Mock Mode)**
  ```bash
  cd ~/franka_ros2_ws
  source install/setup.bash
  ros2 launch franka_fr3_moveit_config moveit.launch.py use_fake_hardware:=true load_gripper:=false ee_id:=none robot_ip:=dont_care
  ```

* **Option B: Physical FR3 Robot**
  ```bash
  cd ~/franka_ros2_ws
  source install/setup.bash
  ros2 launch franka_fr3_moveit_config moveit.launch.py use_fake_hardware:=false load_gripper:=false ee_id:=none robot_ip:=<ROBOT_IP>
  ```

---

### Step 2: Start MoveIt Servo
MoveIt Servo handles real-time inverse kinematics (IK) and collision safety. It translates velocity targets into joint trajectories.

In a new terminal:
```bash
cd ~/hans_ws
source install/setup.bash
source ../franka_ros2_ws/install/setup.bash
# Use true with fake hardware, false with the physical FR3.
ros2 launch phantom_panda_teleop servo.launch.py use_fake_hardware:=false
```

---

### Step 3: Start the Haptic Driver & Teleoperation Node
This launches the Geomagic Touch X driver and the mapping node.

In a new terminal:
```bash
cd ~/hans_ws
source install/setup.bash
source ../franka_ros2_ws/install/setup.bash
ros2 launch phantom_panda_teleop teleop.launch.py device_name:="BioRob Haptic Device"
```
> [!NOTE]
> The `device_name` argument defaults to `"BioRob Haptic Device"`. Replace it if your physical device configuration name differs.

* **Option: Teleoperation with RCM Constraint Disabled**
  To test the teleoperation pipeline via direct Cartesian servoing without constraining movement to a Remote Center of Motion (RCM):
  ```bash
  ros2 launch phantom_panda_teleop teleop.launch.py use_rcm:=false
  ```

The Servo node consumes the merged `/joint_states` topic so its planning scene receives
both the seven arm joints and the two finger joints. The teleop node separately consumes
raw `/franka/joint_states` feedback for its velocity and freshness safety checks. On
startup, confirm that Servo prints:

```text
Listening to joint states on topic '/joint_states'
```

Before entering `ACTIVE`, the teleop node verifies that MoveIt Servo has started, that
Servo subscribes to its Cartesian command topic, and that the active arm controller is
subscribed and publishing controller state. A failed check is printed explicitly and
the robot remains `CLUTCHED`.

### Real-hardware diagnostic recording

For the next physical test, record the complete command/feedback chain in a fourth
terminal before engaging the clutch:

```bash
cd ~/hans_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
source ../franka_ros2_ws/install/setup.bash

ros2 bag record -o hardware_teleop_debug \
  /geomagic_touch_x/joy \
  /geomagic_touch_x/joint_states \
  /geomagic_touch_x/twist \
  /tf \
  /tf_static \
  /franka/joint_states \
  /joint_states \
  /servo_node/delta_twist_cmds \
  /servo_node/status \
  /fr3_arm_controller/joint_trajectory \
  /fr3_arm_controller/controller_state \
  /franka_robot_state_broadcaster/robot_state \
  /franka_robot_state_broadcaster/current_pose \
  /franka_robot_state_broadcaster/last_desired_pose \
  /franka_robot_state_broadcaster/measured_joint_states \
  /franka_robot_state_broadcaster/desired_joint_states \
  /phantom_panda_teleop_node/state \
  /rosout \
  /parameter_events
```

Also save these one-time preflight outputs next to the bag:

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic info --verbose /servo_node/delta_twist_cmds
ros2 topic info --verbose /fr3_arm_controller/joint_trajectory
ros2 topic hz /franka/joint_states
```

Expected controller state is `fr3_arm_controller ... active`. The teleop state topic
uses `0=HOMING`, `1=REGISTRATION`, `2=CLUTCHED`, `3=ACTIVE`, and `4=SAFETY_HALT`.

---

## 🎛️ Runtime Operation & Calibration

The system manages the teleoperation sequence using a strict state machine:

```mermaid
stateDiagram-v2
    [*] --> CLUTCHED : Fixed-RCM launch
    [*] --> REGISTRATION : Inserted-tool RCM launch
    [*] --> HOMING : Optional alternate workflow
    HOMING --> REGISTRATION : Optional /proceed service workflow
    HOMING --> CLUTCHED : Release controls, settle, call /proceed (use_rcm=false)
    REGISTRATION --> CLUTCHED : Button 2 or /register_rcm service
    CLUTCHED --> ACTIVE : Hold Button 1 (Front Button)
    ACTIVE --> CLUTCHED : Release Button 1 (Front Button)
    ACTIVE --> SAFETY_HALT : System Anomaly / Collision
    CLUTCHED --> SAFETY_HALT : System Anomaly
```

### 1. Pre-launch manual positioning

1. Mark the shaft circumferentially 80 mm from the distal tip.
2. With the ROS 2 control stack stopped, manually guide the FR3 and insert the tool until the band center coincides with the trocar plane.
3. Release all manual guiding controls without disturbing the robot, then start the RCM launch. The physical launch starts `CLUTCHED` with its configured fixed RCM; the simulation launch skips `HOMING` and registers from the marker.

### 2. Trocar RCM Registration (`REGISTRATION`)
* **Note:** This stage is skipped if `use_rcm` is `false` or `fixed_rcm` is `true` (the physical default).
* **Calibration Steps:**
  1. Confirm Button 1 is released, the 80 mm marker remains centered at the trocar, and the robot is stationary.
  2. Simulation registers automatically. For a non-fixed physical configuration, press Button 2 or trigger registration through the service:
     ```bash
     ros2 service call /phantom_panda_teleop_node/register_rcm std_srvs/srv/Trigger
     ```
  3. The node rejects moving or stale feedback and otherwise transitions to `CLUTCHED`.

### 3. Clutch Mode (`CLUTCHED`)
* **Behavior:** The robot is safely locked/frozen in its current position.
* **Operation:** You can move the haptic stylus freely. The robot will not move. Use this state to adjust your hand posture or rest during operation.

### 4. Active Teleoperation (`ACTIVE`)
* **Engaging Teleop:** Press and hold **Button 1** (the front button on the stylus) to enter `ACTIVE` mode.
* **Movement Mapping (RCM Enabled):**
  * Stylus position maps to a Cartesian tool-tip displacement in the robot base frame using `tip_position_scale_x`, `tip_position_scale_y`, and `tip_position_scale_z` (each defaults to `0.2`, so $1\text{ cm}$ mapped haptic movement requests $2\text{ mm}$ of tip movement on that robot-base axis).
  * The requested tip point is projected into the configured RCM tilt cone and insertion range; targets outside that workspace follow the nearest feasible constrained point.
  * The RCM geometry determines the shaft direction and flange orientation. Stylus orientation and roll are ignored, and the tool's clutch-time axial roll is preserved.
  * The projected shaft direction blends from its clutch-time direction over `tip_direction_transition_depth` because a tip located exactly at the trocar does not define a unique shaft direction.
* **Movement Mapping (RCM Disabled):**
  * Haptic stylus displacements map directly to robot end-effector Cartesian displacements, scaled by the linear scale factor parameter `k_linear` (default `0.2`, so $1\text{ cm}$ haptic movement $\approx 2\text{ mm}$ robot movement).
  * Haptic orientation is ignored and the robot preserves its orientation from clutch engagement.
  * Direct FR3 joint-state feedback is monitored independently; stale feedback or a measured joint speed above the configured guard transitions the node to `SAFETY_HALT`.
* **Tremor Mitigation:** An online minimum-phase first-order low-pass filter (12 Hz cutoff) and a continuous 0.4 mm radial deadband suppress resting tremor with lower group delay.
* **Custom Tool Placeholder:** After registration, press and release **Button 2** to toggle `/phantom_panda_teleop_node/custom_tool_closed` (`false=open`, `true=closed`). No physical tool actuator is connected yet.
* **Disengaging Teleop:** Release **Button 1** to immediately transition back to `CLUTCHED` mode, freezing the robot.

The three RCM position scales can be changed at runtime only while `CLUTCHED`.
For example:

```bash
ros2 param set /phantom_panda_teleop_node tip_position_scale_x 0.16
ros2 param set /phantom_panda_teleop_node tip_position_scale_y 0.20
ros2 param set /phantom_panda_teleop_node tip_position_scale_z 0.12
```

See [velocity_tuning.md](velocity_tuning.md) for the axis convention and the
one-axis-at-a-time tuning procedure.

---

## ⚠️ Safety Boundaries & Warnings

To prevent trial failure in the BioRob challenge, please keep the following limits in mind:
* **Box Displacement Limit:** Do not pull laterally against the trocar port. Moving the trainer box by **more than 20 mm** results in an instant trial failure.
* **Haptic Vibration Limit:** Unstable feedback or haptic device vibrations lasting **longer than 3 seconds** will trigger a safety trial failure. High-frequency tremor suppression is active by default.
* **Workspace Safety Limits:** The teleoperation node restricts the tool elevation angle to a maximum of **30°** ($\phi \le 0.52$ rad) and defaults to insertion depths between **0 cm and 23 cm**. The inserted-tool workflow starts at 8 cm, providing a 4 cm maximum lateral radius at the tilt limit while leaving 17 cm of the 25 cm shaft outside the trocar.
