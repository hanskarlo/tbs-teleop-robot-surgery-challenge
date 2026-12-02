# Geomagic Touch to ESP32 Grasper Bridge

ROS 2 Humble package that maps a dedicated Geomagic Touch Button 2 clutch to a
differential two-servo da Vinci grasper.

While Button 2 is held after RCM registration:

- Stylus left/right motion changes the grasper centerline (yaw).
- Stylus up/down motion closes/opens the jaws.
- Releasing Button 2 holds the current yaw and jaw opening.
- Pressing Button 2 again captures fresh stylus and gripper references, so the
  gripper does not jump when the operator repositions the stylus.

```text
pose <yaw_centerline_radians> <total_jaw_opening_radians>
```

This is important: a jaw command never resets the current yaw, and a yaw command
never discards the current open/closed request.

## ROS interfaces

### Jaw opening

- Topic: `/geomagic_touch_x/joy`
- Type: `sensor_msgs/msg/Joy`
- Button: `buttons[1]`
- Rising edge `0 -> 1`: request CLOSED (`opening = 0 deg`)
- Falling edge `1 -> 0`: request OPEN (`opening = 160 deg` by default)
- Unchanged 200 Hz samples are ignored.
- The first valid Joy sample establishes the edge baseline and is not sent, so
  the firmware retains its deterministic CLOSED startup state.

## Data flow

The teleoperation node consumes `/geomagic_touch_x/joy` and publishes
`/phantom_panda_teleop_node/gripper_haptic_pose` only during a valid,
post-registration Button 2 clutch. A Button 2 press used to capture the RCM is
not forwarded; the operator must release and press it again.

The bridge maps clutch-relative haptic X/Y position to:

```text
servo ID 1 logical angle = yaw - opening / 2
servo ID 5 logical angle = yaw + opening / 2
```

The two targets are transmitted with one synchronous servo-bus write. The
firmware hard-limits both logical servo angles to `-80..+80 deg`, so the
absolute feasible geometry is:

```text
abs(yaw) + opening / 2 <= 80 deg
```

Yaw takes priority. ROS applies the configured soft envelope before sending a
pose, reducing jaw opening near either yaw limit. The firmware repeats the same
calculation against its fixed `80 deg` hard limit as the final safety backstop.
Full `160 deg` opening is therefore possible only at `0 deg` yaw when the ROS
limits use their defaults.

`min_center_degrees`, `max_center_degrees`, and `max_opening_degrees` select
the ROS input envelope without reflashing the ESP32. Defaults are `-25`, `80`,
and `160` degrees. The asymmetric lower yaw limit protects the installed
grasper's physical stop: an Omni request below `-25 deg` is clamped in ROS and
is never sent to the ESP32. ROS rejects yaw limits outside the firmware's
`-80..+80 deg` hard range and openings above `160 deg`.

## Clutch-aware yaw mapping

The default `clutch_relative` mode prevents a jump when the operator disengages
the clutch, repositions the stylus, and engages it again:

1. The first pose after a topic gap captures the current stylus angle and the
   current grasper yaw as references.
2. Subsequent stylus rotation in that clutch session is added to the existing
   grasper yaw.
3. The first pose does not command a new yaw.
4. A silence gap longer than `clutch_gap_s` starts a new reference session.

This preserves the tool yaw across clutch cycles. An `absolute` mode is also
available when the published quaternion already has the desired tool-zero frame.

## Package contents

```text
geomagic_esp32_grasper_bridge/
├── geomagic_esp32_grasper_bridge/
│   ├── __init__.py
│   ├── bridge_node.py
│   ├── gripper_geometry.py
│   ├── orientation.py
│   └── position_mapping.py
├── launch/
│   └── bridge.launch.py
├── resource/
│   └── geomagic_esp32_grasper_bridge
├── test/
│   ├── test_gripper_geometry.py
│   ├── test_orientation.py
│   └── test_position_mapping.py
├── tools/
│   └── keyboard_grasper_control.py
├── package.xml
├── setup.cfg
├── setup.py
└── README.md
```

The matching ESP32 Arduino sketch lives at
[`../../firmware/dual_servo_grasper/dual_servo_grasper.ino`](../../firmware/dual_servo_grasper/dual_servo_grasper.ino)
(see [`../../firmware/README.md`](../../firmware/README.md) for wiring and flashing instructions).

It applies a 0.5 mm position deadband, a 5 Hz first-order low-pass filter,
configurable gains, yaw/opening limits, and a configurable serial rate limit.
The first pose in each clutch session establishes a reference and sends no
command.

The firmware uses differential coordinates:

```text
yaw = 0 deg
opening = 0 deg (CLOSED)
```

It still accepts immediate `0` and `1` commands for manual testing, but those
commands now preserve the current yaw. The ROS bridge normally uses only the
combined `pose` command.

### Absolute encoder telemetry

Once both servo IDs are online, the firmware reads and streams their absolute
encoder positions at 20 Hz over the same 115200-baud USB serial connection:

```text
ENCODER,<ESP32 milliseconds>,<ID 1 counts>,<ID 5 counts>
```

For example:

```text
ENCODER,15230,2017,2084
```

Positions use the STS3215's absolute encoder count range of `0..4095`. A value
of `-1` means that the corresponding servo did not answer the sample's
pre-read ping. The stream uses a non-blocking `millis()` schedule, and servo
reads have a bounded timeout so serial commands remain responsive if
communication is interrupted. Change `ENCODER_STREAM_INTERVAL_MS` in the
firmware to adjust the default 50-millisecond/20-Hz interval.

When the ROS bridge owns the serial port, it drains these lines and displays
them with its other `[ESP32]` diagnostics. Do not open Arduino Serial Monitor at
the same time because only one process can own the port.

### Mechanical zero calibration

Set the installed-tool offsets near the top of the firmware:

```cpp
constexpr float SERVO_1_ZERO_BIAS_DEGREES = -20.0f;
constexpr float SERVO_5_ZERO_BIAS_DEGREES = 15.0f;
```

The firmware clamps each servo in logical coordinates before adding these
offsets. Consequently, the offsets translate the permitted physical target
range but do not change its 160-degree logical span.

## 2. Install host dependencies

From the workspace root:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select geomagic_esp32_grasper_bridge \
  --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## Launch

The physical integrated launch starts the bridge when explicitly enabled:

```bash
ros2 launch phantom_panda_teleop rcm_real.launch.py \
  enable_grasper_bridge:=true \
  grasper_serial_port:=/dev/serial/by-id/YOUR_ESP32_DEVICE
```

The bridge can also be launched separately:

```bash
ros2 launch geomagic_esp32_grasper_bridge bridge.launch.py \
  serial_port:=/dev/serial/by-id/YOUR_ESP32_DEVICE \
  baud_rate:=115200 \
  joy_topic:=/geomagic_touch_x/joy \
  button_index:=1 \
  pose_topic:=/phantom_panda_teleop_node/filtered_haptic_pose \
  stylus_rotation_axis:=yaw \
  yaw_mapping_mode:=clutch_relative \
  rotation_sign:=1.0 \
  rotation_gain:=1.0 \
  min_center_degrees:=-25.0 \
  max_center_degrees:=80.0 \
  max_opening_degrees:=160.0 \
  center_deadband_degrees:=0.25 \
  clutch_gap_s:=0.10 \
  max_serial_pose_rate_hz:=50.0
```

Only one process may own the ESP32 serial port.

## Mapping parameters

| Parameter | Default | Meaning |
|---|---:|---|
| `pose_topic` | `/phantom_panda_teleop_node/gripper_haptic_pose` | Button 2 clutch-only pose stream |
| `orientation_sign` | `1.0` | Set `-1.0` to reverse left/right yaw |
| `orientation_gain_degrees_per_meter` | `600.0` | Tool yaw gain |
| `opening_sign` | `-1.0` | Negative maps up/down to close/open |
| `opening_gain_degrees_per_meter` | `900.0` | Jaw opening gain |
| `min_center_degrees` | `-25.0` | Lower yaw input limit; values below it never reach the ESP32 |
| `max_center_degrees` | `80.0` | Upper yaw input limit; firmware hard limit |
| `max_opening_degrees` | `160.0` | Maximum total jaw opening |
| `position_deadband_m` | `0.0005` | Stylus tremor deadband |
| `position_filter_cutoff_hz` | `5.0` | Stylus low-pass cutoff |
| `center_deadband_degrees` | `0.25` | Minimum yaw update |
| `opening_deadband_degrees` | `0.25` | Minimum opening update |
| `clutch_gap_s` | `0.10` | Gap that starts a new no-jump session |
| `max_serial_pose_rate_hz` | `50.0` | Maximum changed-pose command rate |

The real robot launch uses conservative `30 deg` yaw, `45 deg` opening, and
`25 Hz` serial limits.

## Direction and gain tuning

Test slowly with the tool unloaded. If left/right is reversed:

```bash
orientation_sign:=-1.0
```

The default haptic frame uses positive Y for upward motion. If the installed
driver reports the opposite convention, set:

```bash
opening_sign:=1.0
```

Use the component that changes monotonically for the physical stylus motion you
intend to map. Do not infer the correct component from one quaternion sample
alone; verify it against observed motion.

### Adjust angular gain

For half-scale tool yaw:

```bash
rotation_gain:=0.5
```

For a 2:1 tool response:

```bash
rotation_gain:=2.0
```

The final yaw target is clamped to `[min_center_degrees, max_center_degrees]`
both while processing haptic input and immediately before serial transmission;
the ESP32 then independently applies its `-80..+80 deg` logical hard limit.

### Use absolute mapping

```bash
yaw_mapping_mode:=absolute absolute_yaw_offset_degrees:=0.0
```

Absolute mode maps the selected Euler component directly into tool yaw. It may
jump when clutching unless the upstream pose frame is already clutch-relative.

## 8. Expected runtime behavior

| Event | Result |
|---|---|
| ESP32 boots | CLOSED at zero yaw |
| First Joy sample | Baseline only; no serial command |
| Button rising edge | CLOSED at current yaw |
| Button falling edge | OPEN request at current yaw |
| Clutch engages | Capture a no-jump yaw reference |
| Stylus rotates while clutch held | Update tool yaw, preserving jaw state |
| Clutch disengages | Hold the last tool yaw and jaw target |
| Clutch re-engages | Capture a new stylus reference at the held tool yaw |
| USB reconnects | Resend the latest full pose once after ESP32 startup |
| ROS node exits | Servos hold the last target |

## 9. Optional keyboard utility

Install its extra dependency:

```bash
python3 -m pip install --user pynput
```

Run it only when the ROS bridge is stopped:

```bash
python3 tools/keyboard_grasper_control.py \
  --port /dev/serial/by-id/YOUR_ESP32_DEVICE
```

Controls:

- Left/Right: yaw centerline at `-/+10 deg/s`
- Up/Down: increase/decrease total jaw opening at `10 deg/s`
- Space: stop changing targets
- R: reset yaw to zero
- Esc: exit while servos hold the last target

The keyboard utility uses the firmware's full `+/-80 deg` centerline and
`160 deg` total-opening envelope. It does not use the ROS limit parameters, so
change its constants directly if a softer manual-testing range is required.

## 10. Run the math tests

## Tests

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test --packages-select geomagic_esp32_grasper_bridge
colcon test-result --verbose
```

## Safety and communication notes

- The bridge does not continuously retransmit unchanged jaw or yaw state.
- The 50 Hz setting is only a maximum rate for changed pose targets.
- The ESP32 independently streams `ENCODER` feedback at 20 Hz; this telemetry
  is not a command heartbeat.
- There is no communication-timeout watchdog in edge/state-change mode because
  normal inactivity and a disconnected host are indistinguishable without a
  heartbeat.
- Mechanical offsets and the firmware's `+/-80 deg` hard logical limit must be
  validated on the assembled tool before loaded operation. Configure smaller
  ROS limits whenever the mechanism or experiment requires them.
- Because yaw and opening share the same two servos, they are not independent at
  the edge of the motion envelope; ROS reduces opening as yaw grows, and the
  firmware independently enforces its hard envelope.
