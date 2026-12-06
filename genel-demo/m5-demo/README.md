# M5 demo: simulation and dashboard

Everything is simulation; no robot exists yet. This folder shows that M5's promises are feasible, using the real
protocol, M1's real URDF and M4's real gait code. One command starts a desktop application with the dashboard,
the bridge, a virtual robot and a test camera. It runs on Windows, macOS and Linux.

> **Layout (genel-demo).** This folder mirrors the main repo and runs on its own: `laptop/bridge/` (the bridge),
> `laptop/common/` (`hexproto.py`), `sim/`, `dashboard/`, `laptop/tests/bridge/` (tests), `demo/` (app launcher, stand-in
> behavior, M4 build helper). Copies of `interfaces/`, `config/`, `geometry/` are inside so nothing outside is needed.
> Run the app: `python demo/hexplorer_app.py` (from this folder). Tests: `./run_tests.sh`. Where the text below says
> `hexplorer_app.py`, `auto_stub.py` or `setup_m4.py`, they are in `demo/`. M4's code that the kinematic robot uses is in `gait/`
> (identical copies of `m4-demo/gait/`, see its README); `setup_m4.py` builds its C library.

## Run

One-time setup. Only Python 3.11+ is needed; the same script works on Windows, Linux and macOS:

```
python install.py          # Windows
python3 install.py         # Linux / macOS
python3 install.py --test  # the same, then run the tests
```

`install.py` creates `.venv`, installs `requirements.txt`, downloads the dashboard libraries (three.js, urdf-loader,
uPlot) at the versions in `dashboard/package-lock.json` (no Node/npm needed) and builds M4's C kinematics with
`demo/setup_m4.py`. It uses the first C compiler that works (`cc`, `gcc`, `clang`); if there is none (Windows has none by
default, minimal Linux neither), it installs the zig C compiler from PyPI (`ziglang`) into `.venv`. No admin rights
or sudo are needed: on Debian/Ubuntu without `python3-venv` it gets pip with PyPA's `get-pip.py`. Running it again is
safe; finished steps are skipped. (`./run_tests.sh` is the other way: it uses a Python you set up yourself, `PY=...`.)

Windows notes (fixed in the code, branch `ali/m5-windows-fix`): UDP sockets are made with `hexproto.udp_socket()`, which
turns off Windows' "connection reset" error on UDP (otherwise the bridge stopped listening if it started before the
robot); the dashboard's HTTP server has a listen backlog of 128 (otherwise the 3D twin's parallel mesh requests were
refused); tests read files as UTF-8. Not testable on Linux: these were verified on Windows 11 by the branch's author.

Start (on Windows write `.venv\Scripts\python` instead of `.venv/bin/python`):

```
.venv/bin/python demo/hexplorer_app.py                  # app window: kinematic robot (M4 gait), test camera
.venv/bin/python demo/hexplorer_app.py --robot fake     # no M4 code needed
.venv/bin/python demo/hexplorer_app.py --auto           # plus a stand-in behavior program on cmd_auto
.venv/bin/python demo/hexplorer_app.py --robot replay   # newest recording plays back as the robot
.venv/bin/python demo/hexplorer_app.py --browser        # same, in the default browser
.venv/bin/python -m pytest                         # 33 tests
```

Real robot later: `hexplorer_app.py --robot none --robot-host hexplorer.local --cam http://hexcam.local:81/stream`.

The kinematic robot needs M4's `m4-demo/` folder (branch `ali/m4-demo`). It is found at `../m4-demo/gait` (next to this folder),
at `gait/` (merged repo), or set `HEX_M4_DIR`. If it is missing or cannot be built, the app falls back to the fake robot.

## What is here

| File | Submodule | What it does |
|---|---|---|
| `laptop/common/hexproto.py` | (M2+M5) | Python mirror of `interfaces/protocol.h`: pack, unpack, validate |
| `laptop/bridge/bridge.py` | S1 + S4 | the only gateway: UDP 4210/4211 ↔ WebSocket 8765; arbitration by mode, stop always passes; 20 Hz command; `status`; records every packet to `data/recordings/` |
| `dashboard/` | S2 + S3 | the dashboard: 3D twin (M1's URDF posed by the 18 commanded angles, roll/pitch/yaw, ToF rays), 5 live plots, 5 gait parameters with ranges from `config/`, mode switch, arm, e-stop, actions, keyboard/buttons/gamepad, video panel that measures resolution, fps and delay |
| `sim/virtual_robot.py` | S5 | fake robot (step 1) and kinematic robot (step 2: M4's `gait.py` + C IK); plays M2's robot side: validation, clamping, action counter, state machine, watchdog, battery, ToF ray casting in a walled arena |
| `sim/replay.py` | S4 | a recorded session plays back as a fake robot |
| `sim/test_cam.py` | – | MJPEG test stream in the ESP32-CAM format, with a timestamp per frame |
| `demo/auto_stub.py` | – | stand-in for M4's behavior (walk, turn at walls) to show the mode switch; the real one is M4's |
| `demo/hexplorer_app.py` | – | desktop app: starts all of the above, opens the dashboard in a native window (pywebview) |
| `install.py` | – | one-step setup on any OS: `.venv`, Python packages, dashboard libraries, M4's library |
| `demo/setup_m4.py` | – | builds M4's C kinematics as a shared library on any OS |
| `laptop/tests/bridge/` | – | protocol C/Python check (rule 9) and end-to-end system tests |

## Promises (module documentation, M5 section 3)

| Promise | State in this demo |
|---|---|
| P1 3D twin ≥ 5 Hz, all 18 angles | Done. Twin updates at 25 Hz (shown in the Link card); URDF generated from geometry.yaml by M1. |
| P2 ≥ 5 live plots | Done: joint angles, foot trajectories (top + side), roll/pitch, voltage/current, gait phase + swing legs. |
| P3 five live parameters | Done: gait type, step height, step length, speed, body height; ranges from `config/gait_params.yaml`. |
| P4 gamepad or GUI, remote ↔ autonomous | Done: buttons, keyboard, Gamepad API (A arm, B e-stop, Y mode). Stop passes in every mode (tested). |
| P5 video ≥ 320×240, ≥ 10 fps, ≤ 1 s | Done on the test stream: 320×240, 15 fps, ~5 ms measured on the page. Real camera: M2. |
| P6 MuJoCo robot, maze loop | In M4's demo (`m4-demo/gait/python/mujoco_walk.py`, `m4-demo/laptop/behavior/maze_walk.py`): the same gait code in physics. Not yet behind the UDP protocol. |

Tests (all pass): sizes and offsets of every field match `protocol.h` (compiled C++ probe); link up at 50 Hz telemetry
and 20 Hz commands; arbitration; stale source = no motion; stop from the dashboard, from `cmd_auto` and from
`cmd_remote` in autonomous mode reaches the robot in < 0.2 s and runs once; watchdog stops the walking robot within
1 s when the bridge dies; parameters clamped; calibration only while idle; kinematic robot equals M4's IK; legs
swing when walking; the limit guard keeps every pose inside the joint limits (and reports "limited"); starting,
turning, reversing and stopping never make a leg jump; recording and replay; wire leg order
matches `conventions.md` and `calibration.yaml`; M4's yaml equals M1's; the URDF is current.

## Where the numbers come from

Rule: **git is the source of truth; where git does not say anything, the module documentation (PDF) still holds.**
Nothing about the robot is typed into the M5 code; it is read from git at start-up (`laptop/tests/bridge/test_sources.py` checks
this). Git files that disagree with each other are used as they are and listed under open points, not edited.

| Data | File (git) | Notes |
|---|---|---|
| Leg numbering on the wire (`q_cmd`, `foot_pos`, `swing_mask`) | `interfaces/conventions.md` §2, `calibration.yaml`, `protocol.h` | **L1 R1 L2 R2 L3 R3** = FL FR ML MR RL RR (test parses the table) |
| Zero pose, H, meaning of `body_height` | `conventions.md` §4, `protocol.h` | `body_height` = offset from the zero pose (femur level, tibia down); 0 = stand in the zero pose, H = 85.4 mm on v1 |
| Geometry, servos, joint limits, sensor poses | `geometry/geometry.yaml` (M1, **v1**, main) | MG90S, 2S, 0.81 kg. Same file as `m4-demo/gait/geometry.yaml` (checked byte for byte; the app warns if they differ). `interfaces/geometry.yaml` is the old v0 placeholder and is **not** used. |
| 3D twin model | `geometry/models/hexplorer.urdf` + `meshes/` (M1) | generated from the yaml; test runs M1's `gen_urdf.py --check`; angles applied by joint name |
| Joint angles of the kinematic robot | M4's `gait.py` + C IK in `m4-demo/` | reads `m4-demo/gait/geometry.yaml`; results re-ordered to the wire order |
| Message layout | `interfaces/protocol.h` (draft v0) | Python mirror checked against it with a C++ compiler |
| Ports, camera URL, watchdog timeout | `config/network.yaml` | used as is |
| Parameter ranges and defaults | `config/gait_params.yaml` | used as is, except the start value of step height (see open points) |
| Battery thresholds | `config/battery.yaml` | used as is (2S thresholds, 8.4 / 7.2 / 6.8 V) |
| What to show (P1–P6), dashboard content, plots, video source, recording | module documentation (PDF), M5 | not contradicted by git |

## Open points for the team (git disagrees with itself, or git is silent)

- **Battery (decided 2026-12-06): 2S.** `config/battery.yaml` now follows `geometry.yaml` (battery_2S): cells 2, 8.4 / 7.2 / 6.8 V
  (per cell 4.2 / 3.6 / 3.4, the same per-cell thresholds as before). Open for M1: a 6 V servo regulator has little room above the 6.8 V cut-off.
- **Step height (decided 2026-12-06: max = default = 15 mm in `config/gait_params.yaml`; the text below is the history, the app's computed start value is now clamped by the 15 mm cap).** Old default 30 mm (`config/gait_params.yaml`): with v1 legs and 40 mm steps the joints leave their
  limits above 24 mm at the zero-pose stand (above ~15 mm at M4's 45 mm). The app therefore *starts* at a value it
  computes from `geometry.yaml` with M4's IK (both gaits, default step length, 5° margin, minus 1 mm, rounded down to
  5 mm: today 20 mm) and prints that on start; the slider range stays the config range. Suggest 20 mm to M4/M2 for
  the config default.
- **Limit guard on the robot** (protocol rule 5: the robot clamps what it cannot do). The virtual robot checks a whole
  gait cycle with M4's IK before using a request. Too high a step for the body height → step height lowered; too long
  a step for a curve → step and turn shortened together (M4: "curves are done with short steps"; 40 mm steps break
  the limits even at 5°/step of turning). Only a lowered *setting* is reported (bit 6 `limited`); shortening a step
  for a curve is normal and silent. M2's firmware needs the same guard (or the same table) before real servos move.
- **Smooth changes:** step, turn, step height and body height move to new values at a finite rate (full step in about
  0.3 s); a stop finishes the step instead of dropping the lifted legs. The stop still reaches the robot at once.
- **Nominal height:** `geometry.yaml` `nominal_femur_axis_height` = 45 mm (M4's demos stand there) while
  `conventions.md` says the zero pose (53.8 mm) is the default stand. M5 follows `conventions.md` + `protocol.h`
  (`body_height` 0 = zero pose); −9 mm on the slider gives M4's 45 mm.
- **Fault bits** are "defined by M2". This demo proposes: 0 comm_lost, 1 joint_limit, 2 battery_warning,
  3 battery_cutoff, 4 estop, 5 ik_unreachable, 6 limited (the robot made a step smaller than asked). The
  dashboard keeps each flag shown for 1.5 s after the last packet that had it, so a one-packet flag does not blink.
- **`protocol.h` is C++** (`enum X : uint8_t`), while M4's notes say C17. Fine for firmware (C++17).
- **Command semantics** (git is silent): the motion request is a body speed (m/s, rad/s); the robot turns it into a
  step capped by the live step length (step = v · duty / frequency). `speed` = gait cycles per second, as in M4's code.
- **Stop** (git is silent on clearing it): action `stop` with the counter; the robot holds `estop` until disarmed.
- **Dashboard technology:** the PDF says Vite + browser. Here it is the same web code (three.js, urdf-loader, uPlot)
  without a build step, in a desktop window (pywebview) so it runs as an application on every OS.