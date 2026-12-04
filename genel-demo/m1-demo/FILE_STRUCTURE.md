# m1-demo: file structure (what every file is and does)

M1 = mechanical and power. In this demo M1 delivers two things:
1. the **geometry package** (`geometry/`): `geometry.yaml` (v1, measured MG90S servo) plus everything generated from it (MuJoCo and URDF models with CAD meshes, a C++ header, 762 IK test vectors, reference kinematics, generators);
2. the **M1 demo** (`demo/` + `tools/`): the real hexapod stands still in the **zero pose**, driven by an ESP32 sketch, with PC-side tests of that sketch.

The folder runs and tests **alone**: `PY=~/venvs/genel-demo/bin/python ./run_tests.sh`. No robot or ESP32 was ever connected; everything is proven on the PC against fake hardware.

Legend: **[RO]** read-only copy that must stay identical to the other modules' copies (`integration/tests/test_contract.py` checks it), **[GEN]** generated file (never edit, regenerate), **[M1]** M1's own source.

## Tree

```
m1-demo/
├── README.md                     overview, wiring, calibration, honest limits
├── DEMO_GUIDE.md                 5-minute demo script + safety steps for the real robot
├── run_tests.sh                  runs all four M1 checks
├── tools/
│   └── gen_zero_pose.py          calibration.yaml + geometry.yaml -> zero_pose_table.h
├── demo/
│   ├── esp32/zero_pose/
│   │   ├── zero_pose.ino         the ESP32 sketch (Arduino IDE)
│   │   └── zero_pose_table.h     [GEN] 18 servo entries (board, channel, pulse, ticks, limits)
│   └── tests/
│       ├── host_harness.cpp      runs the .ino on the PC
│       ├── test_zero_pose.py     pytest: table + generator refusals + sketch behaviour
│       └── arduino_stubs/
│           ├── Arduino.h         fake Arduino core (pins, delay, Serial) that LOGS every action
│           └── Wire.h            fake I2C bus that LOGS every write
├── geometry/                     [RO] M1's published geometry package
│   ├── README.md
│   ├── geometry.yaml             THE source of robot geometry (v1)
│   ├── cpp/hexplorer_geometry.h  [GEN] constexpr geometry for C++
│   ├── data/ik_test_vectors.csv  [GEN] 762 rows: the IK/FK test oracle
│   ├── models/
│   │   ├── hexplorer.xml         [GEN] MuJoCo model with CAD meshes (the one M4 now uses by default)
│   │   ├── hexplorer_simple.xml  [GEN] MuJoCo model, simple shapes only, single file
│   │   ├── hexplorer.urdf        [GEN] URDF for M5's 3D twin
│   │   └── meshes/*.stl          CAD meshes (17 files)
│   ├── python/
│   │   ├── hexplorer_kinematics.py   reference FK/IK
│   │   ├── validate.py               consistency checks of the whole package
│   │   ├── demo_mujoco.py            tripod walk of the reference IK in MuJoCo
│   │   └── requirements.txt
│   └── tools/                    the generators
│       ├── generate_all.py
│       ├── gen_mjcf.py
│       ├── gen_urdf.py
│       ├── gen_cpp_header.py
│       └── gen_test_vectors.py
└── interfaces/                   [RO] the shared contract (same files in every module)
    ├── README.md  protocol.h  protocol.md  conventions.md  geometry.yaml  calibration.yaml
```

## Top level

| File | What it does |
|---|---|
| `README.md` | Explains the folder, the zero pose (coxa straight out, femur horizontal, tibia straight down, all 18 angles 0), the wiring (ESP32 GPIO21 SDA, GPIO22 SCL to both PCA9685 boards at 0x40 left legs and 0x41 right legs, GPIO27 to both OE pins with a 10 k pull-up so servos stay off while the ESP32 boots), how to calibrate (use `s <i> <us>` on the jig, copy `offset_rad` into `calibration.yaml`, regenerate, re-upload), and the honest limits (never run on real hardware; pulse-per-radian is an estimate; the current when 18 servos start together is not measured). |
| `DEMO_GUIDE.md` | How to present M1 in about 5 minutes: setup with the robot (servo power OFF, check wiring, generate table, upload, serial monitor 115200 must print `boards: 0x40 found, 0x41 found`), the one-sentence story, and the "no hardware" fallback that proves the same logic. |
| `run_tests.sh` | Four checks in order: (1) `geometry/python/validate.py` must end `ALL CHECKS PASSED`; (2) `geometry/tools/generate_all.py --check` (generated files match the yaml); (3) `tools/gen_zero_pose.py --check` (table up to date); (4) `pytest demo/tests` (the sketch compiled with `-Werror` and run on the PC). Needs python3 with numpy, pyyaml, pytest, and g++. |

## `tools/`

| File | What it does |
|---|---|
| `tools/gen_zero_pose.py` | Reads `interfaces/calibration.yaml` (board, channel, offset, direction, pulse limits of every servo, M2's file) and `geometry/geometry.yaml` (joint limits and the coupled femur/tibia table). Computes `pulse_us = center_us + direction * (q + offset) * us_per_rad` with q = 0 and writes `demo/esp32/zero_pose/zero_pose_table.h`. **Refuses** to write if the zero pose is outside any joint limit (including the coupled table), a pulse is outside that servo's own min/max, or the servo list is not the 18 expected (leg-major L1 R1 L2 R2 L3 R3, q1 q2 q3, two boards). `--check` exits 1 if the header on disk is stale. |

## `demo/esp32/zero_pose/` (what goes on the ESP32)

| File | What it does |
|---|---|
| `zero_pose.ino` | The sketch. Sequence: 5 s countdown with servo outputs OFF (LED blinks), then it writes all 18 pulses to the two PCA9685 boards while OE is still high (outputs disabled), then enables outputs (OE low). Serial commands at 115200: `z` (go to zero pose), `o` (release outputs), `s <i> <us>` (raw pulse on servo i, for calibration on the jig), `?` (print status and the 18 pulses). Uses only the `Wire` library, no extra libraries. On boot it probes both boards and prints `boards: 0x40 found, 0x41 found` (or NOT FOUND). |
| `zero_pose_table.h` | **Generated.** `struct ZeroServo {board, channel, pulse_us, ticks, min_us, max_us, direction, offset_rad}` and the 18 entries, plus `kBoardAddr = {0x40, 0x41}`, `kCenterUs = 1500`, `kUsPerRad = 636.6`, `kTicksPerPeriod = 4096`, `kPeriodUs = 20000` (50 Hz frame). While the calibration is the placeholder (offset 0), every servo gets 1500 us. |

## `demo/tests/` (the sketch, tested without hardware)

| File | What it does |
|---|---|
| `test_zero_pose.py` | pytest. (1) the generated table is up to date and follows `calibration.yaml` for all 18 servos; (2) the generator REFUSES a zero pose outside the limits or a pulse outside a servo's limits (tested with modified copies of the yaml); (3) compiles the real `zero_pose.ino` with `-Werror` and runs it: servos are off first, the 18 channels get the right pulses while OE is still high, then OE goes low; `o` and `s` commands behave. |
| `host_harness.cpp` | A tiny `main()` that `#include`s the real `zero_pose.ino`, implements the fake Arduino and Wire functions, and runs `setup()`/`loop()` on the PC. Each command-line argument is "typed" into the fake serial port after setup. Prints one event per line: `PIN <n> <0|1>`, `I2C <addr> <bytes...>`, `SERIAL <text>`, `AFTER_SETUP`, `AFTER_CMD <k>`; the test parses this log. |
| `arduino_stubs/Arduino.h` | Declares the fake Arduino core (pins, delay, millis, Serial); the matching implementations live in `host_harness.cpp` and record every action instead of touching hardware. |
| `arduino_stubs/Wire.h` | Declares a fake `TwoWire` I2C bus (`begin`, `setClock`, `beginTransmission`, `write`, `endTransmission`); `host_harness.cpp` implements it and logs every address and byte written. |

## `geometry/` (M1's published package, read-only copy)

| File | What it does |
|---|---|
| `README.md` | M1's description of the package: version v1, dated 2026-12-01; every value in the yaml is tagged `design`, `cad`, `estimate`, `to_be_measured` or `placeholder`. |
| `geometry.yaml` | **The single source of robot geometry** (542 lines): frames, 6 legs (hip positions and yaws, leg order FL ML RL FR MR RR), tripod groups, `leg_chain` (femur axis offsets, link lengths), `joint_limits` (including the coupled femur/tibia table), `operating_envelope` (nominal femur height, stance reach, step capability), `servo` (MG90S: stall torque etc.), `servo_model_sim`, `contact`, `body`, `links` (masses, inertias, collision shapes), `mass_total` 0.812 kg, `sensors` (7 ToF poses, IMU, camera), `materials`, `visual`, `electronics`, `collision`. **The identical file is in `m2-demo/geometry/`, `m3-demo/geometry/`, `m4-demo/gait/`, `m5-demo/geometry/` and `m5-demo/gait/`.** M4 never edits it; its code reads values from it. |
| `cpp/hexplorer_geometry.h` | **Generated** `constexpr` header (namespace `hexplorer::geometry`): number of legs, per-leg data, limits, sensor poses. Header-only, no dynamic allocation, safe for the ESP32. |
| `data/ik_test_vectors.csv` | **Generated** oracle: 762 rows `leg,x,y,z,q_coxa,q_femur,q_tibia,status` where status is `ok`, `not_allowed` (reachable but outside the coupled limits) or `unreachable`. A correct IK reproduces q to < 1e-6 rad. M4's GoogleTest checks all rows. |
| `models/hexplorer.xml` | **Generated** MuJoCo model: CAD meshes for looks, primitive shapes for collision (foot spheres, shin capsules, a torso hull), 18 position actuators. Since 2026-12-04 this is M4's **default** physics model. |
| `models/hexplorer_simple.xml` | **Generated** MuJoCo model, same physics, simple shapes only, one file. |
| `models/hexplorer.urdf` | **Generated** URDF (links torso, `<leg>_coxa/femur/tibia/foot`; joints named like the wire joint names) used by M5's three.js twin. Mesh paths are relative, so it must stay next to `meshes/`. |
| `models/meshes/*.stl` | CAD meshes: `top_plate`, `bottom_plate`, `hip_mounts`, `hip_servos`, `torso_collision_hull`, and per leg side (`_L`/`_R`) `coxa`, `femur`, `femur_servo`, `tibia`, `tibia_servo`, `foot`. |
| `python/hexplorer_kinematics.py` | Reference FK/IK (class `Hexapod`, `LEGS`) with the frame conventions in its docstring (body frame x forward, y left, z up; leg frame rotated by hip yaw; joint signs). The generators and `validate.py` use it. |
| `python/validate.py` | Run after any change: yaml loads; every generated file is up to date; IK/FK round trips and the CSV is reproduced; MuJoCo models load and foot sites equal the Python FK; URDF kinematics equals FK; keyframes are inside the limits and the robot stands stably; ToF cones do not hit the robot's own legs (WARN only, sensor poses are placeholders). |
| `python/demo_mujoco.py` | M1's starting-point demo: stand or tripod-walk the reference IK in MuJoCo, optional `--headless --plot --csv` (the CSV also logs the 7 simulated ToF distances for M3). Not a finished gait. |
| `python/requirements.txt` | Packages for the geometry Python code. |
| `tools/generate_all.py` | Regenerates (or with `--check`, only verifies) every derived file below. |
| `tools/gen_mjcf.py` | yaml -> `models/hexplorer.xml` and `hexplorer_simple.xml`. |
| `tools/gen_urdf.py` | yaml -> `models/hexplorer.urdf`. |
| `tools/gen_cpp_header.py` | yaml -> `cpp/hexplorer_geometry.h`. |
| `tools/gen_test_vectors.py` | yaml + reference IK -> `data/ik_test_vectors.csv`. |

## `interfaces/` (read-only copy of the repo contract)

The same six files exist in every module folder and in `integration/reference/`.

| File | What it is |
|---|---|
| `README.md` | Who owns what and the rule that changes need a PR approved by every affected module plus a version bump. |
| `protocol.h` | C structs of the wire protocol (draft v0): `HexHeader`, `HexCommand`, `HexTelemetry` (includes `q_cmd[18]`, ToF mm, roll/pitch, flags), `HexCalibration`; magic `0x4858`, ports 4210 (commands) and 4211 (telemetry), 6 legs, 18 joints, 7 ToF. |
| `protocol.md` | Rates, ports, message content, laptop WebSocket topics (8765) and the protocol rules. |
| `conventions.md` | Frames and units, leg numbering (wire order L1 R1 L2 R2 L3 R3), joint signs, **zero pose (section 4)**, servo mapping (section 5: the pulse formula). |
| `geometry.yaml` | The older draft geometry (estimates). The real one is `geometry/geometry.yaml`. |
| `calibration.yaml` | Per-servo board, channel, offset, direction, pulse limits, `center_us` 1500, `us_per_rad` 636.6. **Placeholder** (all offsets 0) until the zero-pose jig is used; M2's file. |

## How to run

```
PY=~/venvs/genel-demo/bin/python ./run_tests.sh                              # all checks
~/venvs/mujoco/bin/python geometry/python/demo_mujoco.py                     # watch the reference tripod walk (needs mujoco)
python -m mujoco.viewer --mjcf=geometry/models/hexplorer.xml                 # look at the robot
```
