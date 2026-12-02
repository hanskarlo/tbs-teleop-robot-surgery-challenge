# Custom End-Effector Tool Summary

## Purpose

The custom end effector is a long, trocar-compatible surgical grasper used on
the Franka FR3 for peg-transfer teleoperation.  It is mounted directly to
`fr3_link8`; the standard Franka Hand is intentionally not used.  The tool
shaft is the physical feature constrained by the Remote Center of Motion (RCM)
controller so that it pivots through the trocar centre.

## Components

| Component | Documented specification | Function |
| --- | --- | --- |
| FR3 flange interface | Direct attachment at `fr3_link8` | Couples the custom instrument to the robot in place of the Franka Hand. |
| Main instrument shaft | Physical RCM launch model: 600 mm flange-to-tool-tip length; 8 mm shaft diameter | Provides the rigid instrument axis that passes through the trocar and supports insertion and pivoting. |
| Registration band | Circumferential mark at 545 mm from the flange in the physical launch (55 mm of tip remains beyond the trocar) | Gives the operator a repeatable visual reference for aligning the shaft to the trocar before RCM capture. |
| Distal grasper / jaws | da Vinci-style differential two-servo grasper | Grasps and releases task objects.  Tool centreline yaw and total jaw opening are commanded together. |
| Servo actuators | Two STS3215 bus servos, configured as IDs 1 and 5 | Differential actuation: servo 1 = yaw − opening/2; servo 5 = yaw + opening/2.  Each logical servo command is hard-limited to ±80°, which bounds total jaw opening to 160°. |
| Servo controller | Waveshare Servo Driver with ESP32 | Receives USB serial commands from ROS 2, drives the half-duplex servo bus at 1 Mbaud, and streams absolute encoder readings at 20 Hz.  Its onboard OLED reports status. |
| Zero calibration | Per-servo signed zero-bias constants in firmware | Aligns each installed servo mechanically while retaining the logical command limits. |

## Operating relationship

```text
FR3 link 8 → flange interface → 8 mm instrument shaft → distal grasper/jaws
                                  ↑
                         registration band / trocar reference

ROS 2 grasper bridge → USB serial → ESP32 controller → two differential servos
```

The RCM controller determines the pose of the shaft and flange.  The grasper
bridge separately controls the distal mechanism after RCM registration, with
conservative limits applied before commands reach the ESP32.

## Notes and limits

- The physical launch uses a 600 mm tool model and a 55 mm distal portion beyond
  the trocar at registration.  Measure the assembled tool and update these
  values if its geometry changes.
- At non-zero yaw, available jaw opening is reduced so both servos remain within
  their ±80° limits: `abs(yaw) + opening / 2 <= 80°`.
- Calibrate with the mechanism unloaded before use; the firmware’s supplied
  zero-bias values are explicitly marked as installation-dependent.
- This repository does not include a mechanical drawing, bill of materials, or
  specification for the flange adapter, shaft material, jaw linkage, fasteners,
  wiring harness, or power supply.  Those items should be documented from the
  as-built tool before fabrication or service work.

## Source files

- `docs/teleop_guide.md`
- `src/phantom_panda_teleop/launch/rcm_real.launch.py`
- `src/phantom_panda_teleop/config/teleop_params.yaml`
- `src/TBS-Lab-Biorob-Workshop-Challenge/README.md`
- `src/TBS-Lab-Biorob-Workshop-Challenge/dual_servo_grasper/dual_servo_grasper.ino`
