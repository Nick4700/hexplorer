# Shared conventions

Source: Design Manual, chapter 4. Every module uses these and refers to them instead of redefining
them. Changes follow manual 1.4 (agreed by all affected modules first).

## 1. Frames and units

- **Body frame B:** origin at the plan-view centre of the body, at the height of the coxa joints.
- **Axes:** +x forward, +y left, +z up (right-handed).
- **World frame W** (simulation and dashboard): +z up, origin where the robot starts.
- **Units inside all code:** metres, radians, seconds. Degrees appear only in the UI and in documents.

## 2. Legs

| Index | Name | Position | Nominal mounting yaw (from +x, CCW) | Tripod | PCA9685 | Servo buck |
|---|---|---|---|---|---|---|
| 0 | L1 | Left front   | +45°  | A | #1 (0x40) | Buck 1 (front row) |
| 1 | R1 | Right front  | −45°  | B | #2 (0x41) | Buck 1 (front row) |
| 2 | L2 | Left middle  | +90°  | B | #1 (0x40) | Buck 2 (middle row) |
| 3 | R2 | Right middle | −90°  | A | #2 (0x41) | Buck 2 (middle row) |
| 4 | L3 | Left rear    | +135° | A | #1 (0x40) | Buck 3 (rear row) |
| 5 | R3 | Right rear   | −135° | B | #2 (0x41) | Buck 3 (rear row) |

- **Tripods:** A = {L1, R2, L3}, B = {R1, L2, R3}.
- **Bucks:** each buck powers one leg from each tripod, so its load stays steady through a step.
- **Mounting yaws** are nominal; corner yaws are M1's design choice, between 30° and 45°.

## 3. Joints and positive directions

Each leg has a **coxa** (q1, at the body), **femur** (q2) and **tibia** (q3). The leg frame has its
origin on the coxa axis; its z axis is body +z; its x axis points radially outward along the mounting
yaw; its y axis is z × x.

| Joint | Rotation axis | Positive rotation |
|---|---|---|
| Coxa q1  | +z of the leg frame | Counter-clockwise seen from above |
| Femur q2 | −y of the leg frame (after coxa rotation) | Femur tip goes up |
| Tibia q3 | −y of the leg frame (after coxa rotation), relative to femur | Foot swings outward (leg extends) |

Left/right servo mirroring is **not** part of the kinematics; it is absorbed per servo by calibration.

## 4. Zero pose

With the body level: the femur points straight out along the leg's x axis (coxa), the femur is
horizontal, and the tibia is perpendicular to the femur, pointing straight down.
The zero pose is also the calibration pose and the default stand; **H is defined in it**. Other
stances (crouch, raised body) are offsets from it.

## 5. Servo mapping

Only the firmware hardware layer converts joint angles to PWM, using per-servo calibration values
(board and channel, offset at zero pose, direction ±1, pulse limits):

```
pulse_us = center_us + direction * (q + offset) * k_us_per_rad
```

Joint limits are defined once, in `geometry.yaml`, and enforced by the hardware layer whatever the
gait outputs.
