# 02 — Frames and conventions

Everything in this package (`geometry.yaml`, the MuJoCo XML, the URDF, the C++ header, Python) uses exactly these definitions. **Units: m, rad, kg, N·m, s.** The YAML states them in `frames` and `leg_chain`. The C++ header and the URDF use the same joint names, axes and zero pose. If the team manual (§4.3) defines frames differently, tell M1 so one definition wins and everything is regenerated.

![leg side view](../images/leg_frames_side_view.png)

## Body frame
- **Origin:** centre of the **top face of the top body plate**.
- **x** forward, **y** left, **z** up (right-handed; the usual ROS/MuJoCo convention).
- In MuJoCo this is the frame of the `torso` body. Its free joint `root` gives the body pose in the world (`qpos[0:3]` position, `qpos[3:7]` quaternion **w, x, y, z**).

## Legs
| Name | Position | Hip (coxa axis) x, y [m] | Leg yaw [rad] (deg) | Tripod group |
|---|---|---|---|---|
| FL | front left | 0.070, 0.046 | 0.785398 (+45) | A |
| ML | middle left | 0.000, 0.064 | 1.570796 (+90) | B |
| RL | rear left | −0.070, 0.046 | 2.356194 (+135) | A |
| FR | front right | 0.070, −0.046 | −0.785398 (−45) | B |
| MR | middle right | 0.000, −0.064 | −1.570796 (−90) | A |
| RR | rear right | −0.070, −0.046 | −2.356194 (−135) | B |

Leg order everywhere (`leg_order` in the YAML; arrays, MuJoCo joints and actuators, URDF joints, the C++ `Leg` enum, telemetry): **FL, ML, RL, FR, MR, RR**, and within a leg **coxa, femur, tibia**. Index = 3 × leg_index + joint_index. PCA9685 0x40 drives the left legs (FL, ML, RL) and 0x41 the right legs. The channel map belongs to M2's `calibration.yaml`.

## Leg frame (identical definition for all six legs)
- **Origin:** on the leg's coxa (hip) axis, at body height z = 0.
- **x_leg:** horizontal, pointing outward along the leg's neutral direction = the body x axis rotated by the leg's yaw about z.
- **z_leg:** up (same as body z).
- **y_leg = z × x** (to the left when looking outward along the leg).
- Body → leg: subtract `hip_xy`, then rotate by −yaw about z. The frames are **not** mirrored for right legs. The mirror-image construction of the right legs only shows up in the sign of the foot's lateral offset (below).

## Joints and positive directions
| Joint | Axis (leg frame) | Zero | Positive rotation means |
|---|---|---|---|
| `q_coxa` | +z_leg, through the hip axis | leg points straight out along x_leg | leg swings **counter-clockwise seen from above** (same for left and right legs) |
| `q_femur` | −y_leg, through the femur axis | femur horizontal | **knee goes up** |
| `q_tibia` | −y_leg, through the knee axis | tibia points straight down | **foot swings outward** (away from the body) |

All are right-hand-rule rotations about the stated axis. Femur and tibia mean the same thing physically on left and right legs. For the coxa, "+ = counter-clockwise from above" means + moves a left leg's foot *backward* and a right leg's foot *forward* (for the middle legs). Gait code must take that into account (the reference IK does it automatically, because it works with foot positions).

**Zero pose** (all q = 0): every leg straight out, femur horizontal, tibia vertical. This is a reference pose, not a good standing pose: the feet are too far out for the servos' torque (see `04`).

## Kinematic chain (leg frame, metres)
```
hip axis (0, 0, 0)  --coxa joint, axis +z-->
  femur axis at (0.020, 0, -0.0316) after the coxa rotation   --femur joint, axis -y-->
    knee axis 0.036 further along the femur                   --tibia joint, axis -y-->
      foot tip 0.0538 from the knee along the tibia (straight down at zero pose),
      in the plane y_leg = foot_lateral_offset  (left legs -0.0145, right legs +0.0145)
```
The **foot point** used everywhere (IK targets, MuJoCo site `<leg>_foot_tip`, URDF link `<leg>_foot`) is the **tip of the foot ball** (its lowest point at zero pose). The contact sphere (radius 5.5 mm) sits 5.5 mm above the tip along the tibia.

## Names in the generated files
URDF: links `torso`, `<leg>_coxa`, `<leg>_femur`, `<leg>_tibia`, `<leg>_foot`; revolute joints `<leg>_coxa|femur|tibia`; fixed joint `<leg>_foot_fixed`. C++: `hexplorer::geometry::kLegs[FL..RR]`, enums `Leg` and `Joint`.

### MuJoCo
- Bodies: `torso`, `<leg>_coxa`, `<leg>_femur`, `<leg>_tibia` (e.g. `FL_femur`). Each leg body's frame sits on its joint, with axes parallel to the leg frame at zero pose.
- Joints and actuators: `<leg>_coxa`, `<leg>_femur`, `<leg>_tibia`. Free joint: `root`.
- `qpos` layout: `[0:7]` root (x y z qw qx qy qz), then 18 joint angles in the leg order above (`qpos[7]` = FL_coxa … `qpos[24]` = RR_tibia). `ctrl` has 18 entries in the same order (joint angle targets, rad).
- Sites: `<leg>_foot_tip`, `<leg>_foot_touch` (touch sensor volume), `imu`, `tof_<name>` (z axis = viewing direction). Camera: `esp32cam`.
- Sensors: `imu_acc`, `imu_gyro`, `torso_quat`, `torso_pos`, `<leg>_<joint>_torque` (servo torque), `<leg>_contact` (foot contact force, simulation only), `tof<slot>_<name>` (ToF distance, −1 = nothing within 1.2 m).
