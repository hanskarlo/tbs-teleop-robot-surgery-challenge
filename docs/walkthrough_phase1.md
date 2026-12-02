# Walkthrough: Phase 1 (Driver Enhancements)

This document details the modifications made to the `geomagic_touch_x_ros2` package and documents how to run and verify the new `sensor_msgs/msg/Joy` buttons publisher.

---

## 🛠️ Changes Implemented

We modified the core C++ driver for the 3D Systems Touch device to expose the haptic stylus button states over a standard ROS 2 topic:

1.  **[device.hpp](https://github.com/hanskarlo/geomagic_touch_x_ros2/blob/main/include/geomagic_touch_x/device.hpp):**
    - Added `HDint buttons` to the device `State` structure.
2.  **[device.cpp](https://github.com/hanskarlo/geomagic_touch_x_ros2/blob/main/src/device.cpp):**
    - Inside the scheduler haptic loop callback (`on_device_state_`), added a call to read the button bitmask from the device using OpenHaptics:
      ```cpp
      hdGetIntegerv(HD_CURRENT_BUTTONS, &state->buttons);
      ```
3.  **[geomagic_touch_x_component.cpp](https://github.com/hanskarlo/geomagic_touch_x_ros2/blob/main/src/geomagic_touch_x_component.cpp):**
    - Included the standard `<sensor_msgs/msg/joy.hpp>` header.
    - Declared a `sensor_msgs::msg::Joy` publisher (`joy_pub_`) initialized to publish on `~/joy`.
    - Inside the update callback timer (`on_update_`), mapped the OpenHaptics bitmask constants (`HD_DEVICE_BUTTON_1` and `HD_DEVICE_BUTTON_2`) to the joy message button array:
      ```cpp
      joy_msg.buttons.resize(2);
      joy_msg.buttons[0] = (state.buttons & HD_DEVICE_BUTTON_1) ? 1 : 0; // Front button (Clutch)
      joy_msg.buttons[1] = (state.buttons & HD_DEVICE_BUTTON_2) ? 1 : 0; // Rear button (Gripper toggle)
      ```
    - Published the joy message at the driver's update rate (default 200 Hz).

---

## 🧪 Verification & How-To Guide

Here are the step-by-step instructions to compile, run, and verify the changes on the physical setup.

### Step 1: Compilation
Ensure the workspace is compiled using `colcon`:
```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select geomagic_touch_x --symlink-install
```

### Step 2: Running the Driver
Start the driver by specifying the exact haptic device name configured on your system (e.g., `"BioRob Haptic Device"` or `"Default Device"`):
```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch geomagic_touch_x device_driver.launch.py device_name:="BioRob Haptic Device"
```

### Step 3: Verifying the Joy Topic
To inspect the button states in real-time, open a new terminal and source the workspace:
```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /geomagic_touch_x/joy
```

#### Expected Output
*   **Idle Stylus (No Buttons Pressed):**
    ```yaml
    header:
      stamp:
        sec: <timestamp>
        nanosec: <timestamp>
      frame_id: touch_x_ee
    axes: []
    buttons:
    - 0
    - 0
    ```
*   **Button 1 Pressed (Front / Clutch):**
    ```yaml
    buttons:
    - 1
    - 0
    ```
*   **Button 2 Pressed (Rear / Gripper):**
    ```yaml
    buttons:
    - 0
    - 1
    ```
