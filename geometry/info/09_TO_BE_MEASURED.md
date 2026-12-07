# 09 — To be measured / to be designed

Values in `geometry.yaml` that come from the CAD model, datasheets or placeholders and must be confirmed on the real hardware. Each one names exactly what to measure and which YAML key it updates. M1 publishes the results as a new geometry version; the generated files and checks follow automatically.

## Geometry (affects IK directly)
| # | Quantity (current value) | What exactly to measure | YAML key |
|---|---|---|---|
| G1 | Femur axis height below the body origin (31.6 mm) | On the assembled robot, with a femur horizontal: the vertical distance from the **top face of the top plate** to the **centre of the femur servo's output shaft**. | `leg_chain.femur_axis_offset_z` |
| G2 | Foot lateral offset (14.5 mm) | Leg at zero pose (straight out, femur horizontal, tibia vertical), seen from above: the sideways distance between the **hip servo's shaft centre line** and the **centre of the foot ball**, measured square to the leg. One left and one right leg. | `leg_chain.foot_lateral_offset_abs`, `legs.*.foot_lateral_offset` |
| G3 | Tibia length (53.8 mm) | From the **centre of the tibia servo's shaft** to the **tip of the foot ball**, along the tibia. | `leg_chain.tibia_length` |
| G4 | Femur length (36 mm) and hip → femur axis (20 mm), both design values | Check: shaft centre to shaft centre. | `leg_chain.femur_length`, `femur_axis_offset_x` |
| G5 | Coupled joint limits | On the assembled robot, move each joint slowly by hand (servos unpowered) or in small commanded steps, and note where parts touch. Check at least the corners of the table in `04`. | `joint_limits.*` |

## Sensors and camera (mounts to be designed; currently placeholders)
| # | Quantity | What exactly to measure / decide | YAML key |
|---|---|---|---|
| P1 | ToF positions and viewing directions (7) | When the mounts exist: each sensor's optical centre in the body frame, and its viewing direction. The front-angled tilt angle. The side-pair baseline (distance between the front and rear sensor of a side). | `sensors.tof.units[*].pos/dir`, `side_pair_baseline_m` |
| P2 | IMU pose | Where the MPU6050 chip sits in the body frame, and which way its x/y/z axes point. | `sensors.imu.pos/rpy` |
| P3 | Camera pose | The lens centre in the body frame, its viewing direction and tilt. | `sensors.camera.pos/dir/up` |
| P4 | Camera field of view | From M3's camera calibration. | `sensors.camera.fovy_deg` |
| P5 | ToF usable range | On the maze wall and floor materials: the minimum and maximum reliable distance. | `sensors.tof.range_m` |

## Servos
| # | Quantity | What exactly to measure | Where |
|---|---|---|---|
| S1 | Calibration, **each of the 18 servos** | The pulse width (µs) that puts the joint at q = 0 (zero pose of `02`); the direction sign; the pulse width at a second known angle (e.g. +45°) → µs per degree; the end-stop pulse widths. | M2's `calibration.yaml` |
| S2 | Stall torque | On M1's single-leg test stand: the femur servo pushes the foot onto a kitchen scale at a known horizontal reach; highest steady reading × reach. At the real supply voltage. | `servo.stall_torque` |
| S3 | Speed | The time for an unloaded 60° move (film at 60–120 fps, or time a 180° sweep). | `servo.no_load_speed` |
| S4 | Supply voltage under load | Servo rail voltage while walking. | `servo.supply_voltage` |
| S5 | Pulse width range | The real end points per servo. | `servo.pulse_width_range_us` |

## Mass and components
| # | Quantity | What exactly to measure | YAML key |
|---|---|---|---|
| M1 | Total mass | Weigh the complete robot ready to run, battery included. | `links.torso`, `mass_total` |
| M2 | Part masses | Weigh one of each printed leg part (coxa link, femur plate, tibia, foot) and a servo with its horn. | `links.*` |
| M3 | Battery and electronics | Real battery (capacity, size, mass), and the actual sizes/positions of the boards and regulators. | `electronics`, `links.torso` |

## Environment
| # | Quantity | What exactly to measure | YAML key |
|---|---|---|---|
| E1 | Foot friction | Tilt a loaded foot (or the robot) on the floor/maze material until it slides: μ = tan(angle). With the final foot material (bare PLA or rubber caps). | `contact.friction` |
| E2 | Maze / step dimensions | Wall and step heights and materials of the test course (for the simulation scenes). | — (scene files) |
