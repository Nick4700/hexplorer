# 01 — Robot and system architecture

**Hexplorer** is a six-legged (hexapod) exploration robot, 3D-printed in PLA, with three joints per leg (18 servos). An ESP32 runs the motion and safety on board; a laptop runs the bridge, dashboard, 3D twin, perception and behaviour over WiFi.

![top view](../images/frames_top_view.png)

## The robot (current hardware)
| | |
|---|---|
| Legs / joints | 6 legs × 3 joints (coxa = hip yaw, femur = hip pitch, tibia = knee) = 18 |
| Servos | Tower Pro **MG90S** (metal gear, ~180° travel, **no position feedback**), ~6 V |
| Servo drivers | 2 × PCA9685 (0x40 left legs, 0x41 right legs), 50 Hz |
| Controllers | ESP32 DevKit (main, firmware + motion library); ESP32-CAM (MJPEG video only) |
| Sensors | MPU6050 IMU (0x68); 7 × VL53L0X ToF (0x30–0x36: 3 front high/low/angled, 2 per side); INA226 voltage/current (0x44) |
| Power | 2S LiPo → fuse → shunt → switch → PDB; 2 small regulators (one per side, ≤ 6.0 V to the servos); PDB 5 V to both ESP32s |
| Size | top plate 203 × 179 mm; standing feet span 213 mm (side to side, middle feet) × 200 mm (front to rear) |
| Mass | ≈ 0.81 kg (estimate) |
| Standing height | body top ≈ 77 mm above the ground in the `stand` pose (femur axes at 45 mm) |
| Not in scope | self-righting (dropped; the leg is a plain walking leg) |

**Mechanics:**
- **Body:** two plates joined by pillars, with the battery between them. The hip servos sit vertically in the top plate.
- **Hip joint:** each coxa link hangs below the top plate, held by the hip-servo horn above and a pivot pin in the bottom plate below.
- **Rest of the leg:** the femur is a plate between the femur- and tibia-servo horns. The tibia servo moves with the tibia, which ends in an ⌀11 mm ball foot.
- The legs hang below the top plate, so the body can crouch to about 16 mm ground clearance.

## Who does what (module documentation)
| Module | Runs where | Uses from this package |
|---|---|---|
| **M1** Mechanical & power | — | publishes `geometry.yaml` (this package) |
| **M2** Electronics, firmware & safety | ESP32: hardware layer, comms + watchdog, state machine, safety, calibration (`calibration.yaml`), ESP32-CAM | joint limits for clamping, I²C addresses, sensor slot order → `cpp/hexplorer_geometry.h` |
| **M3** Perception | ESP32: orientation estimator (roll, pitch); laptop: ToF processing, front classifier, wall estimator, ArUco marker | `sensors` (ToF poses/cones/baseline, IMU, camera), body height, simulated ToF/camera in MuJoCo |
| **M4** Gait, kinematics & behaviour | ESP32: C++17 motion library `gait/` (IK/FK, gaits, body controller, sequences); laptop: maze behaviour | `leg_chain`, `legs`, `joint_limits`, `operating_envelope` → header; test vectors; reference IK |
| **M5** Simulation & dashboard | laptop: bridge (UDP ↔ WebSocket), dashboard, three.js twin, recorder, virtual robots (fake, kinematic, MuJoCo) | URDF, MuJoCo model, generators (`tools/`) |

Data path (module documentation): operator or behaviour → bridge (laptop) → **commands over UDP 4210, ~20 Hz** → ESP32 (comms → motion library → 18 joint angles → hardware layer → PCA9685) → servos. Telemetry goes back over **UDP 4211, ~50 Hz** → bridge → WebSocket 8765 → dashboard, perception, behaviour. Video: MJPEG from `hexcam.local:81`. At build time, `geometry.yaml` (M1) and `calibration.yaml` (M2) generate code, the URDF and the MuJoCo model. See `10_DATA_FLOW_AND_INTERFACES.md`.

## Committed capabilities relevant to geometry
- Walking (tripod and wave, turning), uneven terrain, crouch walking, climbing small steps (~20–30 mm), five live gait parameters.
- Maze traversal by wall following with the side ToF pairs; obstacles and steps classified with the front ToFs; ArUco goal marker on the camera.
