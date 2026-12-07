# 10 — Data flow and interfaces

The system architecture comes from the team's module documentation and still holds. This file describes how `geometry.yaml` and its generated files fit into it. Message layouts (`protocol.h`) are defined by M2 and M5, not here.

## Build time: one source, generated outputs
```
geometry.yaml (M1) ──► tools/  ──► models/hexplorer.xml, hexplorer_simple.xml   (M5 virtual robot, M3/M4 tests)
                              ├──► models/hexplorer.urdf                         (M5 three.js twin)
                              ├──► cpp/hexplorer_geometry.h                      (M4 gait/, M2 firmware)
                              └──► data/ik_test_vectors.csv                      (M4 unit tests)
calibration.yaml (M2) ──► firmware servo table (pulse at zero, sign, µs/deg, end stops)
```
- The `tools/` here are M1's reference generators. M5's `tools/` may reuse them or reimplement them. Either way, check the output against these files (and run `python/validate.py`), so C++, Python and the models never drift apart.
- Nothing is hand-copied. A geometry change is a new `geometry.yaml` version followed by regeneration.

## Run time (from the module documentation)
```
gamepad / GUI ─┐                                   ┌─► dashboard (plots, controls, video), 3D twin (URDF), recorder
behaviour (M4) ┼─► bridge (M5) ── UDP 4210, ~20 Hz ─►│ ESP32: comms + watchdog (M2) ─► motion library gait/ (M4)
perception (M3)┘        ▲                            │        ─► 18 joint angles ─► hardware layer (M2): clamp to
                        └──── UDP 4211, ~50 Hz ◄─────┘           joint limits, calibration ─► 2 × PCA9685 ─► servos
                              telemetry                          orientation estimator (M3) ◄─ raw IMU
```
- **Joint angles never leave the robot as commands.** The laptop sends motion commands and gait parameters. The motion library on the ESP32 computes the 18 angles with the kinematics in `03`, using the constants in `cpp/hexplorer_geometry.h`.
- **The hardware layer (M2)** clamps every angle to the joint limits before writing PWM, using `kCoxaLimit`, `kFemurLimit` and `coupledTibiaRange()` from the header. This is a safety net; the motion library should never ask for a disallowed pose in the first place.
- **The twin and plots show commanded angles** (open-loop servos, no measured joint angles). Telemetry should carry the 18 commanded angles in the leg/joint order of `02`, so the URDF twin can apply them by joint name.
- **Perception (M3)** gets the 7 ToF distances in **slot order** (`08`) through telemetry, and converts them to body-frame geometry with `sensors.tof.units[*].pos/dir`.

## What each module takes from this package
| Module | Takes | For |
|---|---|---|
| M2 | `cpp/hexplorer_geometry.h`: joint limits, coupled table, I²C addresses, ToF slot order; `05` (servo, ≤ 6.0 V) | hardware-layer clamping, sensor init, safety |
| M3 | `geometry.yaml` → `sensors`, `body`; simulated ToF/IMU/camera in MuJoCo | front classifier thresholds, wall estimator (baseline), orientation, marker |
| M4 | header constants, `ik_test_vectors.csv`, reference IK, coupled limits, operating envelope | motion library, gait tuning in MuJoCo |
| M5 | URDF, MuJoCo models, generators, `materials`/`visual`/`collision` in the YAML | 3D twin, virtual robots, code generation |
