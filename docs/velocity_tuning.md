# Omni-to-Panda movement and velocity tuning

## What the three new scales control

The Touch/Omni reports stylus pose in `touch_x_base`. Each Button 1 press
captures the current stylus and robot poses as clutch origins. The node then:

1. subtracts the clutch-time stylus position;
2. applies the 0.4 mm radial deadband and 12 Hz minimum-phase first-order filter;
3. rotates the displacement into `fr3_link0`;
4. applies one independent tool-tip sensitivity gain per robot-base axis;
5. projects the desired tool tip into the valid RCM cone and insertion range;
6. reconstructs an RCM-valid flange pose;
7. converts flange pose error to a constrained Cartesian twist for MoveIt Servo.

The direct Touch twist stream also applies one common adaptive scale when stylus
velocity or acceleration exceeds its configured threshold. The common scale reduces
pivot and insertion together, so it cannot rotate the requested motion direction or
break the RCM twist relationship.

The physical axis convention is:

| Omni movement | Robot-base tip request | Parameter |
|---|---|---|
| Omni +Z | robot −X | `tip_position_scale_x` |
| Omni −Z | robot +X | `tip_position_scale_x` |
| Omni +X | robot −Y | `tip_position_scale_y` |
| Omni −X | robot +Y | `tip_position_scale_y` |
| Omni +Y | robot +Z | `tip_position_scale_z` |
| Omni −Y | robot −Z | `tip_position_scale_z` |

Positive and negative motion on one robot axis share the same scale. A value of
`0.2` means 10 mm of stylus displacement requests 2 mm of tool-tip
displacement on that mapped axis. A value of zero disables requests on that
robot axis, which is useful for a controlled dry-run.

With RCM active, a requested tip direction is not the same as flange motion.
The flange pivots and translates so the shaft continues to intersect the
trocar. Near workspace or insertion limits, projection can also reduce or
redirect the requested target. Judge the gain by tool-tip response, not by a
single flange coordinate or joint.

## Why sensitivity is not the same as a speed limit

Before saturation, the translational controller is approximately

```text
commanded speed = kp_pos × flange position error
```

Increasing one tip scale creates a larger target displacement for the same hand
motion, so the robot usually responds faster and travels farther. The existing
global limits still dominate large moves:

- `kp_pos`: how aggressively the robot closes position error;
- `max_linear_vel`: hard Cartesian speed ceiling;
- `max_linear_accel`: speed ramp limit;
- `max_linear_jerk`: acceleration-change limit;
- `max_angular_vel`, `max_angular_accel`, `max_angular_jerk`: pivot/orientation limits.

Do not use unequal Cartesian velocity clipping after RCM coupling. The
translation and rotation must remain coupled to keep the shaft through the
trocar. The per-axis gains act on the desired tip before that safe coupling.

## One-axis-at-a-time procedure

Start with the tool clear of pegs and the shaft centered without lateral load
on the trocar. Keep the existing velocity, acceleration, jerk, joint-speed,
collision, and Servo limits unchanged for the first tuning pass.

1. Release Button 1 and confirm state `2` (`CLUTCHED`):

   ```bash
   ros2 topic echo --once /phantom_panda_teleop_node/state
   ```

2. Set all gains conservatively:

   ```bash
   ros2 param set /phantom_panda_teleop_node tip_position_scale_x 0.10
   ros2 param set /phantom_panda_teleop_node tip_position_scale_y 0.10
   ros2 param set /phantom_panda_teleop_node tip_position_scale_z 0.10
   ```

3. Tune robot X first. Use repeatable 10 mm Omni Z strokes around the clutch
   origin. Increase only `tip_position_scale_x` in steps of `0.02`.

4. Tune robot Y with repeatable 10 mm Omni X strokes, changing only
   `tip_position_scale_y`.

5. Tune robot Z/insertion with repeatable 10 mm Omni Y strokes, changing only
   `tip_position_scale_z`. Start lower here because insertion can contact the
   trainer floor or reach the insertion limit.

6. After every change, press Button 1 from a comfortable centered hand pose.
   Perform at least five strokes in both signs and record overshoot, settling,
   fine-positioning error, and any Servo warning.

7. Stop increasing a gain when response becomes difficult to place accurately,
   overshoot appears, RCM recovery activates, MoveIt Servo warns, or measured
   joint velocity approaches its configured halt guard. Back off by 10–20%.

8. Test diagonals and the actual peg-transfer motion only after all three
   single-axis tests are stable. Unequal gains can make diagonal hand motion
   feel curved, so make a final small balance adjustment.

Runtime scale changes are rejected unless the node is `CLUTCHED`; use decimal
values such as `0.14`. Persist the chosen values in
`src/phantom_panda_teleop/config/teleop_params.yaml` after testing.

An optimum cannot be determined from code alone. It depends on the physical
tool length, insertion depth, trocar friction, robot configuration, and the
operator. For peg transfer, the useful optimum is the highest gain that still
produces repeatable placement without overshoot or safety warnings—not the
highest visually achievable speed.
