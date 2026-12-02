# Embedded Grasper Firmware

This directory contains the microcontroller firmware for the differential two-servo da Vinci-style laparoscopic grasper.

## Contents

- [`dual_servo_grasper/dual_servo_grasper.ino`](dual_servo_grasper/dual_servo_grasper.ino) — ESP32 Arduino sketch controlling two Feetech STS3215 bus servos (`ID 1` and `ID 5`).

## Hardware & Pinout

- **Controller Board:** Waveshare Servo Driver with ESP32
- **Servo Bus (`Serial1`):** Half-duplex TTL UART at `1,000,000` baud
  - `SERVO_RX_PIN`: GPIO `18`
  - `SERVO_TX_PIN`: GPIO `19`
- **Onboard Display (`Wire` I2C):** 128×32 SSD1306 OLED at address `0x3C`
  - `OLED_SDA_PIN`: GPIO `21`
  - `OLED_SCL_PIN`: GPIO `22`
- **Host Interface (`Serial`):** USB-C UART at `115200` baud
- **Actuators:** Two STS3215 serial bus servos programmed to IDs `1` and `5` (scan range `0..20` at boot).

> **Safety Gate:** Motion is enabled at startup **only** when both ID `1` and ID `5` respond on the bus. If exactly one servo is connected, the firmware enters single-servo ID programming mode instead.

## Dependencies & Flashing (Arduino IDE)

1. Install **ESP32 board support** (`esp32` by Espressif Systems) in Arduino IDE (or PlatformIO).
2. Install the following libraries:
   - `STS_Servos` (`STSServoDriver.h`, tested with v1.2.1)
   - `Adafruit_GFX`
   - `Adafruit_SSD1306`
3. Open [`dual_servo_grasper/dual_servo_grasper.ino`](dual_servo_grasper/dual_servo_grasper.ino) in Arduino IDE (folder name matches the `.ino` filename as required by Arduino).
4. Select your ESP32 board and USB port, then compile and upload.

> **Important:** Close the Arduino Serial Monitor before launching [`geomagic_esp32_grasper_bridge`](../software/geomagic_esp32_grasper_bridge/README.md), as only one process can own the serial port.

## Differential Kinematics & Mechanical Zero Calibration

The grasper uses differential coordinates around neutral count `2048` (`4096 / 360` counts/deg):

```text
servo_1_logical_deg = yaw_deg - opening_deg / 2
servo_5_logical_deg = yaw_deg + opening_deg / 2
```

- **Hard Logical Limits:** Each servo is clamped to `[-80°, +80°]` in logical space before calibration bias is added (`abs(yaw) + opening / 2 <= 80°`, max jaw opening `160°`).
- **Calibration Offsets:** Adjust `SERVO_1_ZERO_BIAS_DEGREES` and `SERVO_5_ZERO_BIAS_DEGREES` near the top of [`dual_servo_grasper.ino`](dual_servo_grasper/dual_servo_grasper.ino) after measuring the assembled instrument jaws with the tool unloaded.

## USB Serial Protocol (`115200` baud)

### Host → ESP32 Commands (newline-terminated)
- `pose <yaw_rad> <opening_rad>`: Set tool centerline yaw (radians) and total jaw opening (radians), executed as a synchronized dual-servo bus write.
- `0` / `1`: Manual test commands to open (`160°`) or close (`0°`) jaws while preserving current yaw.

### ESP32 → Host Telemetry
- `ENCODER,<esp32_millis>,<id1_counts>,<id5_counts>`: Streamed at **20 Hz** (`ENCODER_STREAM_INTERVAL_MS = 50`) using raw 12-bit STS3215 encoder counts (`0..4095`), or `-1` if a servo fails its pre-read ping.
