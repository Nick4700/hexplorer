# File structure: genel-demo and the repository above it

Read this first, then the `FILE_STRUCTURE.md` inside each module folder:

| Module | Guide |
|---|---|
| M1 mechanical: geometry package, zero-pose ESP32 sketch | [m1-demo/FILE_STRUCTURE.md](m1-demo/FILE_STRUCTURE.md) |
| M2 firmware core and ESP32 layer | [m2-demo/FILE_STRUCTURE.md](m2-demo/FILE_STRUCTURE.md) |
| M3 perception and ESP32 demos | [m3-demo/FILE_STRUCTURE.md](m3-demo/FILE_STRUCTURE.md) |
| M4 gait, kinematics, behavior, MuJoCo | [m4-demo/FILE_STRUCTURE.md](m4-demo/FILE_STRUCTURE.md) |
| M5 bridge, dashboard, virtual robots | [m5-demo/FILE_STRUCTURE.md](m5-demo/FILE_STRUCTURE.md) |
| All modules together, MuJoCo robot, cross-module tests | [integration/FILE_STRUCTURE.md](integration/FILE_STRUCTURE.md) |

---

# Part 1: `genel-demo/` (this folder)

No robot exists yet, so each module is shown alone, **in simulation**, to prove it is feasible. Every `mN-demo/` folder mirrors the shape of the main repo (so it can later be copied onto the repo root), carries its own read-only copies of the shared files it needs, and has a `run_tests.sh` that runs it **alone**. `integration/` is the only place that connects them.

```
genel-demo/
├── README.md                what the folder is, rules, module table, how to merge later
├── CLAUDE.md                project rules for Claude Code (Ali's instructions)
├── FILE_STRUCTURE.md        this file
├── preflight.sh             one command that checks everything
├── .gitignore               recordings, caches, M3 demo sample files
├── m1-demo/                 M1  geometry package + zero-pose stand
├── m2-demo/                 M2  firmware core + ESP32 layer + host simulator
├── m3-demo/                 M3  perception (Ahmet's PR #2) + ESP32 demos
├── m4-demo/                 M4  gait, kinematics, behavior, MuJoCo   (Ali)
├── m5-demo/                 M5  bridge, dashboard, virtual robots    (Mehmet's PR #1)
└── integration/             launcher, MuJoCo robot, cross-module tests, reference copy of shared files
```

| File | What it does |
|---|---|
| `README.md` | Explains the idea (one demo folder per module), the table of folders with how each runs alone and which guide to read, the suggested demo order (M4 legs and gait, then M3 perception, then M5 dashboard tying it together with `integration`'s `--robot mujoco --m3`), the **rules** (`interfaces/`, `config/`, `geometry/` inside modules are read-only copies from `main` and M1; `test_contract.py` fails if one differs; M5's code is Mehmet's PR #1 and M3's `laptop/`, `firmware/`, `tools/` are Ahmet's PR #2, moved but logic unchanged; generated files such as `firmware/src/generated/` and `build/` are not committed), and how merging later works (`cp -r mN-demo/. <repo>/`; open points: where M1's `geometry/` package lives in the repo, and M4's python files under `gait/python/`). |
| `CLAUDE.md` | The working rules for Claude Code in this folder: Ali owns M4 and helps with M1, M5 twin and the M2/M3/M5 demo material; explain git in plain words and never commit, push or delete without asking; work step by step; M4's four demo scenarios; leg kinematics reference numbers; `m4-demo/gait/geometry.yaml` is M1's file and is never edited by hand; `interfaces/`, `config/`, `geometry/` copies are read-only and changed together only on instruction; `m5-demo` code is Mehmet's and `m3-demo` laptop/firmware/tools is Ahmet's (add files next to them, do not change their logic). |
| `preflight.sh` | Run before the demo: `./preflight.sh` (about 2 min) or `--full` (adds the real-time MuJoCo tests). Runs each module's `run_tests.sh`, then the cross-module checks (`test-contract`, `test-m3-bridge`, `test-m2-bridge`, and with `--full` `test-mujoco`) and builds the M3 demo input samples. One line per result; it must end with **`ALL OK: ready for the demo`**. Uses `GENEL_VENV` (default `~/venvs/genel-demo`). |
| `.gitignore` | Ignores `**/data/recordings/`, `__pycache__/`, `.pytest_cache/`, `**/demo/samples/`. |

## Module folders at a glance

| Folder | Runs alone with | Main contents |
|---|---|---|
| `m1-demo/` | `./run_tests.sh` | `geometry/` (M1's `geometry.yaml` v1, models, meshes, generators, 762 IK test vectors), `demo/esp32/zero_pose/` sketch, `tools/gen_zero_pose.py`, tests of the sketch against a fake Arduino |
| `m2-demo/` | `./run_tests.sh` | `firmware/src/{hal,comms,fsm,safety,motion,estimation,esp32,host}`, 781 C++ checks, a UDP simulator `m2_sim`, `tools/gen_tables.py` |
| `m3-demo/` | `./run_tests.sh` | `laptop/perception/` (terrain, vision, orientation, pipeline), `firmware/src/estimation/orientation.h`, ESP32 demos `imu_tilt` and `two_tof_wall`, `m3_bridge.py` |
| `m4-demo/` | `./run_tests.sh` | `gait/` (C17 kinematics + Python gaits, parameter manager, MuJoCo scripts), `laptop/behavior/` (maze, wall following, maze walk) |
| `m5-demo/` | `./run_tests.sh` or `python install.py --test` | `laptop/bridge/bridge.py`, `dashboard/`, `sim/virtual_robot.py`, `demo/hexplorer_app.py`, a copy of M4's `gait/` |
| `integration/` | `python genel_demo.py ...` | `genel_demo.py`, `mujoco_robot.py`, `reference/`, `tests/` |

## What is shared and copied (do not edit one copy alone)

| Shared thing | Where the copies are | Source of truth |
|---|---|---|
| `interfaces/` (protocol.h, protocol.md, conventions.md, geometry.yaml draft, calibration.yaml, README) | `m1-demo`, `m2-demo`, `m3-demo`, `m5-demo` and `integration/reference/` | repo-level `interfaces/` on `main` |
| `config/` (network, gait_params, battery, README) | `m2-demo`, `m3-demo`, `m4-demo`, `m5-demo`, `integration/reference/` | repo-level `config/` (step height default is now 0.015 m) |
| `geometry.yaml` (M1 v1) | `m1-demo/geometry/`, `m2-demo/geometry/`, `m3-demo/geometry/`, `m4-demo/gait/`, `m5-demo/geometry/`, `m5-demo/gait/` | M1 (`m1-demo/geometry/geometry.yaml`) |
| M1's models, meshes, IK vectors | `m1-demo/geometry/` and `m5-demo/geometry/` (M4 uses M1's model from `m1-demo`) | M1 |
| `hexproto.py` (Python mirror of protocol.h) | `m2-demo/laptop/common/` and `m5-demo/laptop/common/` | identical files |
| `orientation.h` | `m2-demo/firmware/src/estimation/`, `m3-demo/firmware/src/estimation/`, `m3-demo/demo/esp32/imu_tilt/` | M3 |
| M4's `gait/` core (`gait.py`, `gait_path.py`, `hexlib.py`, kinematics C, header, `gen_geometry.py`) | `m4-demo/gait/` and `m5-demo/gait/` | M4 |

`integration/tests/test_contract.py` fails if any of these copies drifts.

## Typical commands

```
./preflight.sh                      # everything must say ALL OK
cd m4-demo && ./run_tests.sh        # one module alone
cd integration && python genel_demo.py --robot mujoco --m3      # the combined demo
```

---

# Part 2: the repository above `genel-demo/` (branch `ali/m4-demo`)

`genel-demo/` sits inside the repository `hexplorer` (remote `Nick4700/hexplorer`). The repository root is the **real project layout** that the team agreed in `docs/decisions/0001-repository-layout.md`; it was created on `main` as a scaffold (folders, READMEs, shared contract files). Almost all code folders at this level are still **empty placeholders** (`.gitkeep`): the real working code of this phase lives in `genel-demo/`. Branch `ali/m4-demo` is Ali's branch; it adds `genel-demo/` and does not touch the root files. (`main` itself is never touched from here.)

Principle of the layout: one folder per deliverable, `interfaces/` as the shared contract agreed before any module depends on it, generated files (URDF, MuJoCo model, firmware tables) never typed by hand but made from the YAML files, and the same motion code (`gait/`) running unchanged on the ESP32 and in simulation.

```
hexplorer/                      (repository root)
├── README.md                   project description, committed features, architecture, modules, layout, working rules, team
├── .gitignore  .gitattributes
├── interfaces/                 THE SHARED CONTRACT
├── config/                     runtime settings
├── docs/                       manual summary, module specs, decision records, source PDFs
├── gait/                       [M4] motion library (placeholder)
├── firmware/                   [M2] ESP32 DevKit firmware (placeholder + platformio.ini)
├── firmware-cam/               [M2] ESP32-CAM video server (placeholder)
├── laptop/                     Python programs (placeholders + pyproject.toml)
├── dashboard/                  [M5] web UI and 3D twin (README only)
├── sim/                        [M5] virtual robots (README only)
├── tools/                      code generation, calibration, replay (README only)
├── mechanical/                 [M1] CAD, STL, BOM (README only)
├── electrical/                 [M1+M2] schematics, wiring, pin map (README only)
├── data/                       recordings, NOT in git (README only)
└── genel-demo/                 this demo (Part 1)
```

Not part of the project and not committed: `.claude/` (Claude Code's local working files and worktrees) and `README.md.save` (a stray editor backup). Do not add them to a commit.

## Root files

| File | What it does |
|---|---|
| `README.md` | **Hexplorer** project page. A hexapod exploration robot (Sixpoint Dynamics, Computer Engineering Project Group 1, final delivery 29 December 2026): 18 servos, 3D-printed body of 20-30 cm, remote over Wi-Fi with live video or autonomous in a loop-free maze until an ArUco marker. Lists the **committed features and their pass criteria** (walking >= 0.15 L/s with tripod and wave; uneven terrain up to 20% H; gap crossing with crouch <= 60% H; climb 30% H; self-righting in 30 s; maze; live camera >= 320x240, >= 10 fps, <= 1 s delay; remote/autonomous switching; stop within 1 s of link loss; 3D twin >= 5 Hz; >= 5 plots; five manual gait parameters). The **architecture** (ESP32 DevKit does everything real-time: gait, kinematics, leveling, state machine, safety, 18 servos through two PCA9685, 7 VL53L0X + MPU6050 + INA226 on one I2C bus; ESP32-CAM only streams MJPEG; the laptop runs bridge, perception, behavior, dashboard and virtual robots) and the **link table** (commands UDP 4210 ~20 Hz, telemetry UDP 4211 ~50 Hz, camera HTTP 81, bridge to laptop programs WebSocket 8765). The module table (M1 to M5 with their folders), the layout tree, the five working rules, the document links and the team list. |
| `.gitignore` | Recordings (`data/*`, kept out of git on purpose), build output, `.pio/`, `node_modules/`, Python caches and `.venv/`, and **`**/generated/`** (files generated from YAML are never committed), editor files. |
| `.gitattributes` | `* text=auto eol=lf`; PDF, PPTX, STL and STEP marked binary. |

## `interfaces/` (the shared contract)

Agreed **before** module code depends on it. A change needs a pull request approved by every affected module and a version bump. Code, URDF and the MuJoCo model are generated from the YAML files, never typed by hand.

| File | Owner | What it is |
|---|---|---|
| `README.md` | all | Table of the files below and the change rule. |
| `protocol.h` | M2 + M5 | **Draft v0** wire protocol as C structs: `HexHeader` (magic `0x4858` "HX", version, type, seq), `HexCommand` (the bridge sends the **full desired state** at ~20 Hz: mode, armed, `v_forward`, `v_sideways`, `yaw_rate`, the five parameters `gait`, `step_height`, `step_length`, `speed`, `body_height`, a one-shot `action` with `action_counter` and `action_arg`, feature bits), `HexTelemetry` (the robot sends at ~50 Hz: uptime, state, `faults` bitmask, last command seq, **commanded** joint angles `q_cmd[18]` leg-major, `foot_pos[6][3]`, roll, pitch, yaw, `upside_down`, `tof_mm[7]` with 0xFFFF = invalid, bus voltage, current, power, energy, battery state, `gait_phase`, `swing_mask`, control-loop time), `HexCalibration` (one servo index and a raw angle, accepted only while idle); feature bits (leveling, auto self-right, ToF reflex); ports 4210 and 4211; 6 legs, 18 joints, 7 ToF. |
| `protocol.md` | M2 + M5 | The rules around it: links and rates, minimum message content, the **laptop WebSocket topics** (8765: `telemetry`, `status`, `cmd_remote`, `cmd_auto`, `params`, `mode`, `perception`), and the 9 numbered protocol rules (send state not events; one-shot actions use a counter; every packet has a versioned header; fixed little-endian binary layout; the robot validates and clamps everything; the watchdog belongs to the robot; the robot reports and the laptop displays; only the bridge arbitrates and a stop always passes; C and Python definitions are checked against each other). |
| `conventions.md` | all | Frames and units (SI), **legs** (wire order L1 R1 L2 R2 L3 R3 = left front, right front, left middle, right middle, left rear, right rear; nominal mounting yaws +45, -45, +90, -90, +135, -135 degrees; tripod A = {L1, R2, L3}, B = {R1, L2, R3}; which PCA9685 board and buck each leg uses), **joint signs**, the **zero pose** (coxa straight out, femur horizontal, tibia straight down), and the **servo mapping** `pulse_us = center + direction * (q + offset) * us_per_rad`. |
| `geometry.yaml` | M1 | The **older draft** geometry (all estimates). M1 has since published the real `geometry.yaml` v1 (see `genel-demo/m1-demo/geometry/`); the repo-level file is still the draft. |
| `calibration.yaml` | M2 | Per-servo board, channel, offset, direction, pulse limits, centre 1500 us, 636.6 us/rad. **Placeholder** until the zero-pose jig is used. |

## `config/`

Runtime settings shared by firmware and laptop programs; values marked *estimate* are tuned in simulation and on the robot. `network.yaml` (watchdog timeout, rates), `gait_params.yaml` (ranges and defaults of the five live parameters, used by the dashboard sliders and the firmware range checks; **step height default is 0.015 m on this branch**), `battery.yaml` (per-cell warning and cutoff thresholds), `README.md`.

## `docs/`

| Path | What it is |
|---|---|
| `docs/manual.md` | Summary of the Design Manual: chapter table (and where each chapter lives in the repo), the **8 architectural rules** (real-time on the robot; heavy work on the laptop; one command path; one gateway; the robot is safe on its own: link loss gives a stable stop within 1 s; commanded not measured angles; one source of truth; same motion code everywhere) and the technology stack (PlatformIO and Arduino-ESP32, C++17 + CMake + GoogleTest, MuJoCo, Python with asyncio and websockets, OpenCV, Vite + three.js + uPlot, ...). |
| `docs/modules/README.md` | The five module specifications at a glance: each module's promises (P1..) and code folders (the specs themselves are in the PDF; when behavior or an interface changes, the pull request updates the spec). |
| `docs/decisions/0001-repository-layout.md` | Accepted 2026-11-30: one repository, one folder per deliverable (manual chapter 11), `interfaces/` as the shared contract, generated files never committed; initial state: `protocol.h` draft v0, `geometry.yaml` estimates, `calibration.yaml` placeholder. |
| `docs/source/` | The source documents: `design-manual.pdf` (the baseline for conventions, hardware, architecture, stack and rules), `module-documentation.pdf` (the five module specs), `project-proposal.pdf`, `proposal-presentation.pptx`, `module-design-overview.pptx`. Binary. |

## Code folders (mostly placeholders on this branch)

| Folder | Owner | What it will hold, and what is there now |
|---|---|---|
| `gait/` | M4 | The C++17 motion library that runs **unchanged** on the ESP32 and in simulation (no Arduino code): kinematics (closed-form IK/FK), gait generator, body controller (height, crouch, IMU leveling), sequences (climb, self-righting), parameter manager. Now: `README.md` and empty `include/hexplorer/`, `src/`, `test/` (`.gitkeep`). M4's working code is in `genel-demo/m4-demo/gait/`. |
| `firmware/` | M2 | ESP32 DevKit firmware (PlatformIO, Arduino-ESP32 with FreeRTOS, C++17, links `gait/`). `platformio.ini` and `README.md` describe `src/{hal,comms,fsm,safety,estimation}`; the folders are empty (`.gitkeep`). Working code: `genel-demo/m2-demo/firmware/`. |
| `firmware-cam/` | M2 | ESP32-CAM that runs **only** an MJPEG server at `hexcam.local:81/stream` (>= 320x240, >= 10 fps, <= 1 s delay within 5 m), never talks to the main ESP32. Empty `src/`. Not done in the demo. |
| `laptop/` | M2+M5, M5, M3, M4 | Python 3 programs (uv, asyncio, websockets); every program talks to the robot **only through the bridge**. `pyproject.toml` (`hexplorer-laptop`, Python >= 3.11, websockets, numpy, ...), `README.md`, and empty packages `common/` (Python mirror of protocol.h), `bridge/` (the only UDP gateway), `perception/` (M3), `behavior/` (M4: wall following, obstacle choice, stop at marker). Each has an empty `__init__.py`. Working code: `genel-demo/m5-demo/laptop/`, `m3-demo/laptop/`, `m4-demo/laptop/behavior/`. |
| `dashboard/` | M5 | Web UI and 3D twin (Vite, three.js with urdf-loader, uPlot, Gamepad API): twin from the URDF at >= 5 Hz, >= 5 plots, the five parameters, mode switch, arm, actions, e-stop. README only. Working code: `genel-demo/m5-demo/dashboard/`. |
| `sim/` | M5 | The three virtual robots that speak the real UDP protocol (fake, kinematic, MuJoCo with torque-limited servos, simulated ToF, IMU and camera, maze scene). README only. Working code: `genel-demo/m5-demo/sim/` and `integration/mujoco_robot.py`. |
| `tools/` | all | Code generation from the YAML files (C++ constants, firmware calibration table, URDF, MuJoCo model), a calibration helper, a recording replayer. README only. |
| `mechanical/` | M1 | CAD, STL, BOM: body shell, six 3-DOF legs, sensor and camera mounts; PETG for load-bearing parts, PLA for brackets; publishes the geometry. README only (M1's package is in `genel-demo/m1-demo/geometry/`). |
| `electrical/` | M1+M2 | Schematics, wiring, pin map. The README already fixes the **power chain** (3S LiPo, fuse, INA226 shunt, switch, PDB, three 20 A row bucks at 6.0-6.5 V to the servos; PDB 5 V to both ESP32 boards; single-point ground; servo power never passes through the PCA9685 boards) and the **I2C bus** (400 kHz, 11 devices: PCA9685 0x40 and 0x41, INA226 0x44, MPU6050 0x68, VL53L0X 0x30-0x36). Note the demo's open question: 2S (geometry v1) vs 3S (main). |
| `data/` | all | Recordings live on the shared drive, **not in git**; the folder is ignored except for its README. |

## How the two parts relate

| Repository root (the plan) | Where the working demo code is |
|---|---|
| `gait/` | `genel-demo/m4-demo/gait/` |
| `firmware/` | `genel-demo/m2-demo/firmware/` |
| `laptop/perception/`, `firmware/src/estimation/` | `genel-demo/m3-demo/` |
| `laptop/behavior/` | `genel-demo/m4-demo/laptop/behavior/` |
| `laptop/bridge/`, `laptop/common/`, `dashboard/`, `sim/` | `genel-demo/m5-demo/` |
| `mechanical/`, geometry files | `genel-demo/m1-demo/geometry/` |
| (cross-module checks) | `genel-demo/integration/` |

When the demo is merged into the repository, each `mN-demo/` is copied onto the repo root (`cp -r mN-demo/. <repo>/`); the shared copies are identical, so they do not conflict, and the `demo/` subfolders (launchers, stand-ins, sketches for the demo) can be left out.
