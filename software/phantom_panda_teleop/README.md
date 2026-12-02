# phantom_panda_teleop

`phantom_panda_teleop` is a ROS 2 package designed for unilateral teleoperation of a Franka Emika Research 3 (Panda/FR3) robot using a 3D Systems Touch (formerly Phantom Omni) haptic device. This package was developed for the **BioRob 2026 Challenge: Dexterous Manipulation for Robotic Surgery**, where the primary objective is to teleoperate the robot to perform a peg-transfer task within a constrained surgical trainer box under Remote Center of Motion (RCM) constraints.

---

## 🦾 System Architecture & Data Flow

Below is the high-level data flow representing how the master device controls the slave manipulator:

```
[ Master Device ]                              [ Teleop Mapping Node ]                         [ Slave Robot ]
3D Systems Touch  -->  ~/joy (100Hz+)  -->   Filters -> RCM Constraint Logic  -->  TwistStamped  -->  MoveIt 2 Servo  -->  Franka Arm
                        (Stylus state)       (Deadband & low-pass filter)         (Cartesian Vel)     (Joint Velocities)   (1 kHz limiter)
```

1. **Haptic Interface Layer (Master)**: The driver publishes the stylus pose and button presses. Teleoperation consumes only stylus position; stylus orientation is ignored.
2. **Teleoperation Mapping Node (Core)**: The `phantom_panda_teleop_node` filters and scales the clutch-relative stylus position into a Cartesian tool-tip target, projects that target into the feasible trocar cone and insertion interval, and reconstructs an RCM-valid flange pose.
3. **Robot Control Layer (Slave)**: MoveIt 2 Servo processes high-rate Cartesian velocity commands (`TwistStamped`), performs real-time inverse kinematics (IK) and safety checks, and streams joint trajectories to `ros2_control` (Franka ROS 2 driver).

---

## 🎛️ Operational State Machine

The node operates a strict internal state machine to manage safety, calibration, and user interaction:

* **`HOMING`**: Optional legacy positioning state for alternate workflows. The inserted-tool `rcm_sim` and `rcm_real` launches skip it completely.
* **`REGISTRATION`**: Stationary inserted-tool capture phase. The configured shaft marker must already be at the trocar; registration reconstructs the RCM from the measured shaft line and configured insertion depth. Simulation captures automatically, while physical hardware requires Button 2 or `~/register_rcm` confirmation. The physical launch overrides the generic 80 mm configuration with its measured 55 mm distal offset.
* **`CLUTCHED`**: The robot's position is frozen (zero velocity is published) while the operator's hand is off the deadman switch (Button 1 = `0`). This allows the operator to comfortably reposition their hand/stylus.
* **`ACTIVE`**: The deadman clutch is engaged (Button 1 = `1`). Stylus movements are dynamically mapped to the robot, enforcing the RCM constraint.
* **`SAFETY_HALT`**: Halts all robot motions immediately if safety violations, singularities, or collisions are detected.

```mermaid
stateDiagram-v2
    [*] --> REGISTRATION : Inserted-tool RCM launches
    [*] --> HOMING : Optional positioning workflow

    HOMING --> HOMING : Hold Button 1\n[haptic positioning jog]
    HOMING --> REGISTRATION : Optional ~/proceed\n[service workflow]
    HOMING --> CLUTCHED : Release and call ~/proceed\n[stationary, use_rcm=false]

    REGISTRATION --> CLUTCHED : Button 2 or ~/register_rcm

    CLUTCHED --> ACTIVE : Haptic Button 1 press (Clutch Engaged)
    ACTIVE --> CLUTCHED : Haptic Button 1 release (Clutch Disengaged)
    CLUTCHED --> CLUTCHED : Hold Button 2\n[gripper clutch]
    ACTIVE --> ACTIVE : Hold Button 2\n[gripper clutch]
    ACTIVE --> CLUTCHED : Max velocity exceeded (Haptic Warning)

    ACTIVE --> SAFETY_HALT : TF lookup fails OR haptic data is stale (age > timeout)

    SAFETY_HALT --> HOMING : ~/proceed service (System Reset)
```

---

## 📐 Remote Center of Motion (RCM) constraint

The RCM is a fixed trocar-centre point, $\mathbf p_c$, expressed in
`fr3_link0`.  The controller constructs every **commanded** flange pose so the
tool shaft passes through this point.  It does not assume that the physical
shaft is perfect: the realized shaft line is measured continuously and checked
separately (see [Runtime monitoring and recovery](#runtime-monitoring-and-recovery)).

### Geometry and sign convention

Let $L$ be the measured flange-to-tip tool length, $r$ the insertion depth
(trocar to distal tip), and $\mathbf u$ a unit vector from the trocar toward
the flange.  The flange, trocar, and tip must remain collinear:

$$
\mathbf p_e = \mathbf p_c + (L-r)\mathbf u,
\qquad
\mathbf p_t = \mathbf p_c-r\mathbf u.
$$

The flange local $+Z$ axis points from the flange toward the tip, so the
required orientation condition is:

$$
\mathbf z_{e,d}=-\mathbf u.
$$

Together, these equations remove lateral motion at the trocar while retaining
insertion/retraction, two pivot directions, and axial roll.  Roll is not
observable from the RCM geometry, so the node preserves the roll present when
the deadman clutch is engaged.  Haptic stylus orientation does not determine
the RCM pose.

### How an RCM-valid command is calculated

When Button 1 enters `ACTIVE`, the node captures the current stylus position,
flange pose, and an RCM-valid tip reference.  It applies a continuous radial
deadband and a first-order low-pass filter to the subsequent clutch-relative
stylus displacement, rotates it into the robot base frame, and applies the
per-axis `tip_position_scale_x/y/z` gains:

$$
\mathbf p_{t,free}=\mathbf p_{t,0}+
\operatorname{diag}(s_x,s_y,s_z)\,{}^{r}\!\mathbf R_h\,
\Delta\mathbf p_{h,filtered}.
$$

The free point is not commanded directly.  The node first forms the inward
vector $\mathbf v=\mathbf p_c-\mathbf p_{t,free}$, projects it into the solid
RCM cone about base-frame $+Z$, and clamps its magnitude to
`min_insertion_depth .. max_insertion_depth`.  The projected vector yields:

$$
r=\|\mathbf v\|,
\qquad \mathbf u=\frac{\mathbf v}{\|\mathbf v\|},
$$

followed by the coupled flange position and orientation above.  A target at the
cone apex has no unique shaft direction; in that case the clutch-time direction
is retained.  Near the apex, the direction is blended over
`tip_direction_transition_depth` to avoid a discontinuous tilt or azimuth
command.

The result is a pose target, not an IK solution.  The node computes flange
position and orientation error from that target, produces a bounded,
acceleration- and jerk-limited `TwistStamped` command, and sends it to MoveIt
Servo.  MoveIt Servo performs differential IK and its own collision,
singularity, and joint-limit checks.

### Registration and fixed RCMs

With `fixed_rcm: true`, `rcm_x/y/z` supply the trocar centre.  For inserted-tool
registration, the operator aligns the circumferential shaft marker with the
trocar plane.  Using the measured tip position and flange $+Z$ axis, the node
calculates:

$$
\mathbf p_c=\mathbf p_t-r_{reg}\mathbf z_e,
$$

where $r_{reg}$ is `registration_insertion_depth`.  It also measures
$L=\|\mathbf p_t-\mathbf p_e\|$ and updates the geometry if the measured tool
length differs from the configured value.  The physical RCM launch captures
the same point from its known flange-to-marker distance after manual alignment,
then locks it for the run.

### Runtime monitoring and recovery

For the measured flange position $\mathbf p_e$ and measured shaft axis
$\mathbf z_e$, the node publishes the shortest distance from the RCM to the
physical shaft line:

$$
e_{rcm}=\left\|(\mathbf p_c-\mathbf p_e)-
((\mathbf p_c-\mathbf p_e)\cdot\mathbf z_e)\mathbf z_e\right\|.
$$

This is a residual, not the target-generation constraint.  It detects flex,
calibration/transform error, tracking error, latency, or contact forces that
can make a real shaft miss an otherwise valid commanded line.  The visual
trocar indicator warns when `rcm_warning_error` is exceeded.  Above
`rcm_activation_max_error`, normal haptic mapping is frozen and bounded lateral
recovery is used until the error stays below `rcm_recovery_exit_error` for
`rcm_recovery_settle_time`; master input is then re-zeroed.  A stale transform,
invalid measurement, or downstream Servo safety condition still transitions the
system to `SAFETY_HALT`.

For the derivation, projection equations, and validation checklist, see
[the RCM formulation note](../../docs/rcm_constraint_formulation.md).

---

## ⚙️ ROS 2 Parameters

All parameters are configured in [config/teleop_params.yaml](config/teleop_params.yaml).

### Node Parameters (`/phantom_panda_teleop_node`)

| Parameter Name | Data Type | Default Value | Description |
| :--- | :--- | :--- | :--- |
| `update_rate` | `double` | `200.0` | Execution frequency (Hz) of the core control and publication loop. |
| `haptic_base_frame` | `string` | `"touch_x_base"` | TF frame ID representing the base of the haptic device. |
| `haptic_ee_frame` | `string` | `"touch_x_ee"` | TF frame ID representing the end-effector/stylus of the haptic device. |
| `robot_base_frame` | `string` | `"fr3_link0"` | TF frame ID representing the base of the Franka robot. |
| `robot_ee_frame` | `string` | `"fr3_link8"` | Franka flange TF frame. The Franka Hand is not loaded. |
| `robot_tool_tip_frame` | `string` | `"biorob_tool_tip"` | Explicit tool-tip TF captured when registering the trocar center. |
| `haptic_pose_topic` | `string` | `"/geomagic_touch_x/pose"` | Direct stylus pose input copied into a lock-free snapshot; TF is a compatibility fallback. |
| `haptic_twist_topic` | `string` | `"/geomagic_touch_x/twist"` | Direct stylus velocity input used by the adaptive command clamp. |
| `robot_pose_topic` | `string` | `"/franka_robot_state_broadcaster/current_pose"` | Direct measured flange pose copied into a lock-free snapshot; TF is a compatibility fallback. |
| `tip_position_scale` | `double` | `0.2` | Legacy startup default copied into any per-axis tip scale that is not explicitly configured. Runtime tuning should use the three parameters below. |
| `tip_position_scale_x` | `double` | `0.2` | Haptic-position to tool-tip-position scale along robot-base X, applied before RCM projection. |
| `tip_position_scale_y` | `double` | `0.2` | Haptic-position to tool-tip-position scale along robot-base Y, applied before RCM projection. |
| `tip_position_scale_z` | `double` | `0.2` | Haptic-position to tool-tip-position scale along robot-base Z, applied before RCM projection. |
| `command_max_tilt_angle` | `double` | `1.0472` | Interior RCM command cone from robot-base $+Z$ (60°). Targets outside it are projected inward. |
| `hard_max_tilt_angle` | `double` | `1.2217` | Empirically validated physical shaft-tilt limit (70°). Reaching it causes `SAFETY_HALT`. |
| `enable_tilt_haptic_cue` | `bool` | `true` | Enables the one-shot haptic cue when the shaft crosses the 60° command cone. |
| `haptic_wrench_topic` | `string` | `"/geomagic_touch_x/command/wrench"` | Touch driver force-command topic. |
| `tilt_cue_force` | `double` | `0.3` | Magnitude in N of each bounded haptic pulse (capped at 1.0 N). |
| `tilt_cue_pulse_duration` | `double` | `0.10` | Duration in seconds of each cue pulse. |
| `tilt_cue_gap_duration` | `double` | `0.08` | Zero-force interval between the two opposite-polarity pulses. |
| `enable_haptic_velocity_cue` | `bool` | `true` | Enables the one-shot cue after an OpenHaptics maximum-velocity warning. |
| `haptic_velocity_cue_force` | `double` | `0.25` | Magnitude in N of each haptic-speed warning pulse (capped at 1.0 N). |
| `haptic_velocity_cue_pulse_duration` | `double` | `0.08` | Duration in seconds of each haptic-speed warning pulse. |
| `haptic_velocity_cue_gap_duration` | `double` | `0.06` | Zero-force interval between the two haptic-speed warning pulses. |
| `tip_direction_transition_depth` | `double` | `0.02` | Insertion over which the projected shaft direction blends from its clutch-time direction, preventing tilt or azimuth steps at zero insertion. |
| `deadband_position` | `double` | `0.0004` | Continuous radial position deadband in meters ($0.4$ mm) to suppress resting tremor. |
| `cutoff_freq` | `double` | `12.0` | Cutoff frequency (Hz) for the minimum-phase first-order low-pass filter. |
| `master_max_velocity` | `double` | `0.25` | Stylus speed threshold (m/s) above which all coupled Cartesian command components are proportionally reduced. |
| `master_max_acceleration` | `double` | `3.0` | Stylus acceleration threshold (m/s²) for the same direction-preserving clamp. |
| `adaptive_min_scale` | `double` | `0.0` | Lower bound for the adaptive command scale in `[0,1]`. |
| `debug_mode` | `bool` | `false` | Enables `steady_clock` ACTIVE-cycle latency measurements. |
| `latency_log_period_cycles` | `int` | `1000` | Number of successful ACTIVE cycles summarized per latency log. |
| `latency_target_us` | `double` | `100.0` | Processing-time target in microseconds; a larger observed maximum is logged as a warning. |
| `filtered_haptic_pose_topic` | `string` | `"~/filtered_haptic_pose"` | Monitoring topic for the clutch-relative, deadbanded and first-order-filtered stylus pose (`geometry_msgs/PoseStamped`). |
| `gripper_haptic_pose_topic` | `string` | `"~/gripper_haptic_pose"` | Raw stylus pose stream published only while a fresh post-registration Button 2 gripper clutch is held (`geometry_msgs/PoseStamped`). |
| `rcm_x` | `double` | `0.57` | Fixed $X$ coordinate of the RCM point in `fr3_link0` (meters). |
| `rcm_y` | `double` | `0.0` | Initial $Y$ coordinate of the RCM point in the robot base frame (meters). |
| `rcm_z` | `double` | `0.175` | Fixed $Z$ coordinate of the RCM point in `fr3_link0` (meters). |
| `rcm_normal_x` | `double` | `0.0` | X component of the fixed trocar-plane normal in `fr3_link0`. |
| `rcm_normal_y` | `double` | `0.0` | Y component of the fixed trocar-plane normal in `fr3_link0`. |
| `rcm_normal_z` | `double` | `1.0` | Z component of the fixed trocar-plane normal in `fr3_link0`; registration captures the aligned shaft direction once. |
| `fixed_rcm` | `bool` | `true` | Hold the configured RCM instead of entering registration; the node starts `CLUTCHED`. |
| `tool_length` | `double` | `0.25` | Length of the custom tool attachment (meters). |
| `min_insertion_depth` | `double` | `0.0` | Minimum permitted tip distance beyond the trocar (meters). |
| `max_insertion_depth` | `double` | `0.23` | Maximum insertion into the trainer box (meters); must remain below `tool_length`. |
| `registration_insertion_depth` | `double` | `0.08` | Known tip distance beyond the trocar when the shaft marker is aligned; mark the shaft 80 mm from its distal tip. |
| `rcm_hole_diameter` | `double` | `0.03` | Diameter of the shaft-normal trocar aperture shown in RViz (meters). |
| `shaft_diameter` | `double` | `0.008` | Physical instrument-shaft diameter (8 mm), validated against the RCM aperture and shown in RViz. |
| `shaft_marker_extension` | `double` | `0.15` | Distance that the shaft alignment line extends beyond the tool tip (meters). |
| `rcm_warning_error` | `double` | `0.002` | Measured shaft-line miss that turns the registered RCM marker red (meters). |
| `rcm_activation_max_error` | `double` | `0.0015` | Shaft-line miss above which normal master mapping is suspended and bounded recovery begins (meters). |
| `rcm_recovery_exit_error` | `double` | `0.00075` | Smaller shaft-line error below which recovery may complete (meters); must be less than `rcm_activation_max_error`. |
| `rcm_recovery_settle_time` | `double` | `0.05` | Time the measured shaft-line error must remain below the exit threshold before mapping is re-zeroed (seconds). |
| `rcm_halt_error` | `double` | `0.004` | Legacy-named large-error warning threshold; shaft-line error no longer causes `SAFETY_HALT` (meters). |
| `rcm_recovery_max_linear_vel` | `double` | `0.003` | Maximum lateral velocity during automatic RCM recovery (meters/second). |
| `custom_tool_state_topic` | `string` | `"~/custom_tool_closed"` | Placeholder custom-tool output; `false=open`, `true=closed`. |
| `use_rcm` | `bool` | `true` | Enables Remote Center of Motion constraints when true. If false, maps inputs directly to Cartesian coordinates. |
| `k_linear` | `double` | `0.2` | Scaling factor for direct Cartesian translation (only used when `use_rcm` is false). |
| `robot_state_timeout` | `double` | `0.10` | Maximum accepted robot TF and direct joint-state feedback age (seconds). |
| `command_chain_timeout` | `double` | `0.25` | Maximum age of Servo output or arm-controller state before reporting a command-chain fault. |
| `positioning_mode` | `string` | `"fixed"` | `fixed`, haptic-driven `haptic_jog`, or optional post-launch `physical_guiding`. The real launch uses `fixed` because hand-guiding is completed before launch. |
| `start_in_registration` | `bool` | `false` | Skip `HOMING` and begin with an already positioned, inserted tool. Used by both top-level RCM launches. |
| `auto_register_rcm` | `bool` | `false` | Automatically capture after stationary feedback. Enabled only by `rcm_sim`; physical capture remains operator-confirmed. |
| `controller_switch_service` | `string` | `"/controller_manager/switch_controller"` | Controller-manager service used to release and restore the real arm controller. |
| `arm_controller_name` | `string` | `"fr3_arm_controller"` | Arm command controller managed during physical guiding. |
| `positioning_max_linear_vel` | `double` | `0.03` | Maximum Cartesian speed during `COARSE` registration alignment (m/s). |
| `fine_positioning_max_linear_vel` | `double` | `0.01` | Maximum Cartesian speed during `FINE` registration alignment (m/s). |
| `positioning_max_angular_vel` | `double` | `0.05` | Maximum Button-1-triggered flange-alignment angular speed (rad/s). |
| `two_stage_haptic_registration` | `bool` | `false` | Enable `COARSE`, `FINE`, and axial-only `INSERT` registration phases. Enabled by `rcm_real`. |
| `startup_align_flange_down` | `bool` | `false` | Align flange local +Z with `fr3_link0` −Z while Button 1 is held. Enabled by `rcm_real`. |
| `startup_alignment_tolerance` | `double` | `0.0174533` | Maximum flange-axis alignment error before Cartesian alignment is enabled (radians). |
| `startup_alignment_settle_time` | `double` | `0.5` | Time that startup alignment must remain within tolerance before haptic positioning is enabled (seconds). |
| `registration_joint_velocity_tolerance` | `double` | `0.01` | Maximum joint speed accepted for proceeding or RCM capture (rad/s). |
| `registration_settle_time` | `double` | `0.5` | Required stationary interval before proceeding or capture (seconds). |
| `joint_velocity_halt_limits` | `double[]` | `[0.4, 0.4, 0.4, 0.4, 0.8, 0.8, 0.8]` | Measured joint-speed guards that transition active teleoperation to `SAFETY_HALT`. |
| `kp_pos` | `double` | `12.0` | Closed-loop proportional tracking gain for Cartesian positions. |
| `kp_rot` | `double` | `8.0` | Closed-loop proportional tracking gain for Cartesian orientations. |
| `max_linear_vel` | `double` | `0.15` | Limit for Cartesian linear velocity command (meters/sec). |
| `max_angular_vel` | `double` | `0.5` | Limit for Cartesian angular velocity command (rad/sec). |
| `max_linear_accel` | `double` | `0.15` | Cartesian linear acceleration limit (meters/sec²). |
| `max_angular_accel` | `double` | `0.6` | Cartesian angular acceleration limit (rad/sec²). |
| `max_linear_jerk` | `double` | `1.0` | Cartesian linear jerk limit (meters/sec³). |
| `max_angular_jerk` | `double` | `4.0` | Cartesian angular jerk limit (rad/sec³). |

### Inspecting and Configuring Parameters

You can inspect parameters on the active `/phantom_panda_teleop_node` with standard ROS 2 commands. Mapping and safety values are loaded at node startup, so change the YAML or pass a different `params_file` and restart the node when tuning them.

1. **List all active parameters:**
   ```bash
   ros2 param list /phantom_panda_teleop_node
   ```

2. **Retrieve the current value of a parameter (e.g., `use_rcm`):**
   ```bash
   ros2 param get /phantom_panda_teleop_node use_rcm
   ```

3. **Change a value for the next launch:**
   ```bash
   # Edit config/teleop_params.yaml, rebuild if not using a symlink install,
   # then restart teleop.launch.py or rcm_sim.launch.py.
   ```

> [!NOTE]
> With `fixed_rcm: true` (the default), `rcm_x/y/z` define the fixed trocar center and registration is disabled. Set `fixed_rcm: false` to use inserted-tool registration, which replaces them with $\mathbf p_{tip}-r_{reg}\mathbf z_{ee}$, where $r_{reg}$ is `registration_insertion_depth` and $\mathbf z_{ee}$ points from flange to tip.

---

## 🏁 ROS 2 Interfaces (Topics, Services & Actions)

### Subscriptions
* **`/geomagic_touch_x/joy`** (`sensor_msgs/msg/Joy`):
  Listens to haptic buttons.
  - Button 1 (Front Button): Clutch deadman switch.
  - Button 2 (Rear Button): RCM capture during `HOMING`/`REGISTRATION`; independent gripper clutch after capture.

### Publications
* **`/servo_node/delta_twist_cmds`** (`geometry_msgs/msg/TwistStamped`):
  Cartesian velocity commands published to MoveIt Servo at the frequency specified by `update_rate`.
* **`~/state`** (`std_msgs/msg/Int8`):
  Current state for diagnostics and rosbag capture (`0=HOMING`, `1=REGISTRATION`, `2=CLUTCHED`, `3=ACTIVE`, `4=SAFETY_HALT`).
* **`~/rcm_markers`** (`visualization_msgs/msg/MarkerArray`):
  The 30 mm trocar ring normal to the registration-time shaft axis, exact RCM center, live shaft centerline, lateral-error line, and status label for RViz.
* **`~/rcm_error`** (`std_msgs/msg/Float64`):
  Shortest distance in meters between the registered RCM center and the measured flange-Z shaft line.
* **`~/gripper_haptic_pose`** (`geometry_msgs/msg/PoseStamped`):
  Raw stylus pose published at the control-loop rate only while Button 2 is held
  after registration. The ESP32 bridge maps X left/right to gripper yaw and Y
  up/down to jaw close/open. A registration press is never forwarded; Button 2
  must be released and pressed again.

When launched through `rcm_sim.launch.py`, RViz displays the complete visual-only
end-effector chain: the fixed main shaft, `biorob_grasper_hinge_joint` at its
endpoint, and a distal grasper shaft. The grasper shaft is driven clutch-relative
from the filtered haptic pitch, which is the component of haptic orientation
about the hinge's local +Y axis. It has a conservative ±31.5° travel limit;
the one-DoF hinge intentionally cannot reproduce the other two haptic rotation
components. `biorob_tool_tip` remains the fixed main-shaft RCM frame, while the
moving distal tooltip is `biorob_grasper_tooltip`. The articulated grasper
carries no collision geometry, so RCM registration and MoveIt safety behaviour
remain unchanged.

For a simulated haptic device, `rcm_sim.launch.py` auto-registers the RCM and
starts in `CLUTCHED`. Hold Button 1 to enter `ACTIVE`, then send pitch velocity
on `/sim_haptic/twist_cmd` to articulate the grasper shaft:

```bash
ros2 topic pub --rate 50 /sim_haptic/twist_cmd geometry_msgs/msg/TwistStamped \
  "{twist: {angular: {y: 0.2}}}"
```

### Services
* **`~/register_rcm`** (`std_srvs/srv/Trigger`):
  Service alternative to Button 2. It captures `biorob_tool_tip`, updates `rcm_x/y/z`, and transitions from `REGISTRATION` to `CLUTCHED`. Capture is rejected for a pressed clutch, moving/stale robot feedback, or a tool-tip frame not aligned with flange local +Z.
* **`~/proceed`** (`std_srvs/srv/Trigger`):
  Proceeds from `HOMING` only after positioning controls are released and the arm is stationary. The transition goes to `REGISTRATION` if `use_rcm` is true, otherwise to `CLUTCHED` after any required controller reactivation.

The Franka Hand and `franka_gripper` driver are intentionally absent from both launch paths.

---

## 🛠️ Build and Execution Instructions

### Sourcing & Compilation
Always source the workspace setup before compiling:
```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

To compile only the teleop package:
```bash
colcon build --packages-select phantom_panda_teleop --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### Launch Steps

#### MoveIt planning and execution from RViz

The planning launch is independent of the teleoperation stack. It starts
`move_group`, RViz, the BioRob tool model, and a trajectory controller exposing
`/fr3_arm_controller/follow_joint_trajectory`.

Test with fake hardware first:

```bash
ros2 launch phantom_panda_teleop moveit_rviz.launch.py
```

In RViz, select `fr3_arm` in the MotionPlanning panel, drag the goal-state
interactive marker, choose **Plan**, and then **Execute**. The fake-hardware path
uses a position interface so the commanded motion is visible in RViz.

For the physical FR3, unlock the robot and enable its external activation mode,
then run:

```bash
ros2 launch phantom_panda_teleop moveit_rviz.launch.py \
  use_fake_hardware:=false robot_ip:=<ROBOT_IP>
```

The physical path uses an effort-command `JointTrajectoryController` with the
standard Franka joint gains. RViz defaults to 10% velocity and acceleration
scaling. Do not run this launch at the same time as `rcm_real.launch.py` or
`biorob_moveit.launch.py`; each launch owns the arm hardware and activates a
different controller named `fr3_arm_controller`.

#### One-command RViz simulation

This path uses fake FR3 hardware and a fresh 200 Hz simulated haptic TF/Joy source:

```bash
ros2 launch phantom_panda_teleop rcm_sim.launch.py
```

To control the same fake FR3 simulation with a paired physical Geomagic Touch,
replace the simulated haptic source with the real driver:

```bash
ros2 launch phantom_panda_teleop rcm_sim.launch.py \
  use_haptic_driver:=true device_name:='Default Device'
```

Set `device_name` to the exact OpenHaptics name configured during pairing. The
launch argument is `use_haptic_driver` (including the final `r`). Only one of the
real or simulated haptic sources is launched.

The simulation controller manager is isolated at
`/rcm_sim_control/controller_manager`, so it does not collide with a separately running
Franka `/controller_manager`. Confirm both simulation controllers with:

```bash
ros2 control list_controllers \
  --controller-manager /rcm_sim_control/controller_manager
```

The RViz overlay uses:

- Blue shaft band: the 80 mm insertion mark that represents the trocar plane.
- Orange/green/red ring: RCM aperture, normal to the current measured shaft axis.
- Cyan line: measured shaft centerline and its extension.
- Green ring: registered shaft miss is within `rcm_warning_error`.
- Red ring/segment: measured shaft miss exceeds the warning threshold.

The fake robot's existing startup pose is treated as already inserted through a trocar
at the blue band. The launch skips `HOMING`, starts in `REGISTRATION`, and automatically
computes the trocar as

$$\mathbf p_{rcm}=\mathbf p_{tip}-0.08\mathbf z_{ee}.$$

After stationary feedback has been present for `registration_settle_time`, state changes
automatically to `CLUTCHED` (`2`). There is no initial jog or Button 2 registration step:

```bash
ros2 topic echo --once /phantom_panda_teleop_node/state
```

Override the simulated marker depth only if the URDF marker is changed to match:

```bash
ros2 launch phantom_panda_teleop rcm_sim.launch.py \
  registration_insertion_depth:=0.08
```

Engage the deadman to start RCM-constrained teleoperation; simulated input stops
automatically 150 ms after Twist messages stop:

```bash
ros2 service call /sim_haptic/set_clutch std_srvs/srv/SetBool "{data: true}"
```

Monitor the numerical constraint error independently of RViz:

```bash
ros2 topic echo /phantom_panda_teleop_node/rcm_error
```

#### Physical FR3 and physical haptic

The real-hardware launch is intentionally separate from `rcm_sim.launch.py`:

```bash
ros2 launch phantom_panda_teleop rcm_real.launch.py \
  robot_ip:=<ROBOT_IP> device_name:="BioRob Haptic Device"
```

The ESP32 grasper is intentionally disabled by default. Enable it only after
unloaded calibration and only with a stable device path:

```bash
ros2 launch phantom_panda_teleop rcm_real.launch.py \
  robot_ip:=<ROBOT_IP> device_name:="BioRob Haptic Device" \
  enable_grasper_bridge:=true \
  grasper_serial_port:=/dev/serial/by-id/<ESP32_DEVICE>
```

For this launch, the bridge consumes `~/gripper_haptic_pose`, which exists only
while a fresh post-registration Button 2 press is held. Left/right stylus motion
orients the gripper and up/down closes/opens it. The launch limits yaw to
30 degrees, requested opening to 45 degrees, and changed serial targets to
25 Hz. These are conservative software limits, not a substitute for confirming
the ESP32 mechanical-zero calibration, hard stops, and emergency stop with the
tool unloaded.

Before launch, attach the 600 mm tool and use the Franka hand-guiding controls to
align the shaft with the physical trocar. Insert until the circumferential marker
545 mm from the flange coincides with the trocar plane, then release the guiding
controls and ensure the arm is stationary.

The real launch starts directly in `REGISTRATION` and the arm controller holds the
existing pose. It does not reorient or jog the robot. After stationary feedback is
available, press Button 2 once. The node captures
`p_rcm = p_flange + 0.545 z_flange`, records the trocar visualization plane normal
from the shaft axis, locks the RCM for the session, and enters `CLUTCHED` (`2`).
Subsequent insertion is unrestricted within the configured tool limits; the marker
is not continuously enforced.

Do not engage Button 1 for normal teleoperation until state is `2`:

```bash
ros2 control list_controllers -c /controller_manager
ros2 topic echo --once /phantom_panda_teleop_node/state
```

After registration, release Button 2. Hold it again to engage the no-jump
gripper clutch; releasing it holds the current gripper pose. Button 1 remains
the arm clutch, and both buttons may be held together. No Franka gripper
process, finger model, or gripper controller is loaded.

#### 1. Start MoveIt, controllers, and robot hardware/simulation
For simulation/fake hardware:
```bash
ros2 launch phantom_panda_teleop biorob_moveit.launch.py use_fake_hardware:=true
```
For physical robot:
```bash
ros2 launch phantom_panda_teleop biorob_moveit.launch.py use_fake_hardware:=false robot_ip:=<ROBOT_IP>
```

#### 2. Start MoveIt Servo and the velocity bridge
```bash
ros2 launch phantom_panda_teleop servo.launch.py use_fake_hardware:=<true-for-fake-or-false-for-physical>
```

#### 3. Launch the Teleop node & Haptic Driver
```bash
ros2 launch phantom_panda_teleop teleop.launch.py use_rcm:=true
```
*(Optionally override the parameter configuration file by passing `params_file:=/path/to/yaml`)*

Servo intentionally runs without a pose-IK plugin and uses its differential Jacobian
solver for streamed Cartesian twists. The startup warning
`No kinematics solver instantiated ... Will use inverse Jacobian` is therefore expected;
the unified launch does not start MoveGroup or planned trajectory execution.

`servo.launch.py` also starts a bounded 100 Hz velocity bridge. The
`RealtimeServoVelocityController` consumes that stream in the ros2_control 1 kHz
update loop and rate-limits every individual hardware command. This final real-time
stage is important: limiting only successive ROS messages still creates 10 ms
velocity steps at the FCI interface, which can trigger libfranka's joint acceleration
or jerk discontinuity reflex. Both stages ramp safely toward zero when input becomes
stale. The hardware controller also refuses activation while measured joint velocity
exceeds `activation_velocity_tolerance` and holds a zero command for
`activation_hold_time` after activation. This prevents a new FCI velocity session from
starting while the arm is still settling or with an immediately queued Servo command.

The arm controller is intentionally streaming-only and does not expose a
`FollowJointTrajectory` action. Position and insert the physical tool before starting
the RCM launch.

#### 4. Calibrate and Teleoperate
1. Mark the physical shaft circumferentially 80 mm from the distal tip.
2. Before launch, manually guide the FR3 and align the band center with the trocar plane.
3. Release manual control and launch the stack without disturbing the pose.
4. Simulation registers automatically. On physical hardware, wait for state `1` and press Button 2; successful capture advances to state `2` (`CLUTCHED`).
5. Hold Button 1 to enter `ACTIVE`. Hold Button 2 for gripper control:
   left/right changes yaw and up/down closes/opens the jaws.

If Button 1 is pressed while the shaft line misses the registered RCM, the node enters
bounded recovery instead of rejecting activation or entering `SAFETY_HALT`. Keep the
stylus still and continue holding Button 1. Master translation, insertion, and tool
roll are ignored while the shaft is corrected at no more than
`rcm_recovery_max_linear_vel`. Two short opposing haptic pulses indicate that recovery
has completed and the clutch-relative mapping has been re-zeroed. Releasing Button 1
at any time immediately freezes the robot; use this if the shaft loads the trocar or
the trainer box moves.

## CSV data logging

The package provides a passive logger for the seven arm joints, the measured
`fr3_link8` pose, desired and actual RCM points, RCM error, and commanded haptic
force. The actual RCM is the closest point on the measured link8 local `+Z` shaft
line to the desired trocar center. Haptic force columns include XYZ in newtons,
magnitude in newtons, and a unit direction vector (zero when force magnitude is
zero).

After starting the teleoperation stack, run:

```bash
ros2 launch phantom_panda_teleop teleop_csv_logger.launch.py \
  output_directory:=teleop_logs log_rate:=100.0
```

The node prints the absolute output path and creates a timestamped CSV. To select
one exact path instead, use `output_file:=/absolute/path/trial.csv`. The logger does
not publish robot or haptic commands. Its default input topics match `rcm_real` and
`rcm_sim`; each topic can be overridden with a launch argument.
