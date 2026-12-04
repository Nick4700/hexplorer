# m5-demo: file structure (what every file is and does)

M5 = simulation and dashboard (Mehmet's PR #1, moved into the repo layout; Windows fixes from branch `ali/m5-windows-fix` applied on 2026-12-04). It shows, **with no robot**:
- the **bridge** (`laptop/bridge/bridge.py`): the only gateway between the robot (UDP 4210 commands out, 4211 telemetry in) and the laptop programs and dashboard (WebSocket 8765);
- the **dashboard** (`dashboard/`): 3D twin of M1's URDF posed by the 18 commanded angles, five live plots, the five gait parameters, mode switch, arm, e-stop, actions, keyboard/gamepad, video panel that measures resolution, fps and delay;
- **virtual robots** (`sim/`) that speak the real UDP protocol: a fake one (synthetic telemetry) and a kinematic one that runs **M4's real gait and C inverse kinematics** (no physics); plus a recording replayer and an MJPEG test camera;
- a **desktop application** (`demo/hexplorer_app.py`) that starts all of it in one window.

Runs and tests **alone**: `PY=~/venvs/genel-demo/bin/python ./run_tests.sh` (33 tests, about 30 s) or set up with `python install.py`. The MuJoCo robot, the M2 firmware robot and M3 perception join it in `integration/`.

Legend: **[RO]** read-only copy identical to the other modules', **[M4 copy]** byte-identical copy of M4 files (`integration/tests/test_contract.py` checks it), **[GEN]** generated or downloaded, not committed.

## Tree

```
m5-demo/
├── README.md  DEMO_GUIDE.md  DEMO_GUIDE_TR.md  STUDY.md  STUDY_TR.md
├── install.py            one-step setup on Windows, Linux, macOS
├── run_tests.sh          builds M4's C library, then pytest
├── pytest.ini            testpaths and import paths
├── requirements.txt      pyyaml websockets pillow pywebview pytest numpy
├── .gitignore            .venv/ __pycache__/ .pytest_cache/ dashboard/node_modules/
├── laptop/
│   ├── common/hexproto.py          Python mirror of protocol.h   (identical to m2-demo's)
│   ├── bridge/bridge.py            the bridge
│   └── tests/bridge/               test_protocol.py  test_sources.py  test_system.py
├── sim/
│   ├── virtual_robot.py            fake and kinematic robots
│   ├── replay.py                   recording -> fake robot
│   └── test_cam.py                 MJPEG test camera
├── demo/
│   ├── hexplorer_app.py            desktop application launcher
│   ├── auto_stub.py                stand-in autonomous behavior (cmd_auto)
│   └── setup_m4.py                 builds M4's C library as a shared library without CMake
├── dashboard/                      index.html style.css app.js twin.js video.js package.json package-lock.json   (node_modules/ downloaded, not in git)
├── gait/                           [M4 copy] the part of M4 that M5 uses
├── data/recordings/                session recordings (git-ignored)
├── interfaces/                     [RO] protocol.h protocol.md conventions.md geometry.yaml calibration.yaml README.md
├── config/                         [RO] network.yaml gait_params.yaml battery.yaml README.md
└── geometry/                       [RO] M1's package: geometry.yaml, models/ (urdf, xml, meshes), python/, tools/, data/, cpp/
```

## Documents, setup and runner

| File | What it does |
|---|---|
| `README.md` | The M5 overview: layout note, setup and start commands, Windows notes, file table, the six promises (P1 twin >= 5 Hz, P2 five plots, P3 five parameters, P4 gamepad/GUI and modes, P5 video 320x240 / 10 fps / <= 1 s, P6 MuJoCo maze loop) with their state, and the tests. |
| `DEMO_GUIDE.md` / `DEMO_GUIDE_TR.md` | Script for presenting M5 in about 10 minutes (this folder's version in English; Mehmet's original in Turkish). |
| `STUDY.md` / `STUDY_TR.md` | Learning notes and professor questions. |
| `install.py` | Needs only Python 3.11+. Creates `.venv` (gets pip with `get-pip.py` when the system has no `ensurepip`), installs `requirements.txt`, **downloads the three dashboard libraries** (three.js 0.170.0, uPlot, urdf-loader) at the versions and hashes in `dashboard/package-lock.json` (no Node/npm), then builds M4's C library via `demo/setup_m4.py` (installing the `ziglang` compiler from PyPI if no C compiler works). `--test` runs the tests at the end. Safe to re-run. |
| `run_tests.sh` | `demo/setup_m4.py` (builds the C library) then `pytest -p no:cacheprovider`. Uses `PY=` for the Python to use. |
| `pytest.ini` | `testpaths = laptop/tests/bridge`, `pythonpath = laptop/common laptop/bridge sim`. |
| `requirements.txt` | `pyyaml>=6 websockets>=14 pillow>=10 pywebview>=5 pytest>=8 numpy` (numpy is needed by M1's `gen_urdf.py` that a test runs). |

## `laptop/common/` and `laptop/bridge/`

| File | What it does |
|---|---|
| `laptop/common/hexproto.py` | Python mirror of `interfaces/protocol.h`: constants (ports 4210/4211, magic 0x4858, 6 legs, 18 joints, 7 ToF), `GAITS`, `ACTIONS`, `STATES`, `FAULTS` (bit names), `WIRE_LEGS` L1 R1 L2 R2 L3 R3 vs geometry names FL FR ML MR RL RR, the field layouts of `HexCommand`/`HexTelemetry`/`HexCalibration`, `pack/unpack/decode`, `default_command`, loaders for the yaml files (`geometry()`, `gait_param_config()`, `network_config()`, `battery_config()`), and **`udp_socket(host, port)`** (a bound non-blocking socket; on Windows it turns off the "connection reset" error so asyncio keeps reading). **Byte-identical to `m2-demo/laptop/common/hexproto.py`.** |
| `laptop/bridge/bridge.py` | The bridge (M5 S1 + S4). One asyncio process holds the UDP socket and the WebSocket server. Sends the full command state to the robot at a fixed 20 Hz, one-shot actions with a counter; **arbitration by mode** (remote mode uses `cmd_remote`, autonomous uses `cmd_auto`; a source quiet for more than 0.5 s counts as "no motion"); **a stop always passes**, from any source in any mode, and goes out at once; clamps parameters to `config/`; accepts calibration packets; relays `perception`; publishes `telemetry` (decimated to the UI rate), `status` (link, rates, latency, recording) and the `config` message (parameter ranges and geometry for the dashboard). `Recorder` writes every UDP packet in and out with a timestamp to `data/recordings/*.jsonl`. Also serves the dashboard and the URDF over HTTP on port 8000 (static, localhost; the listen backlog is 128 so Windows does not refuse the twin's parallel mesh requests). Topics in: `cmd_remote, cmd_auto, params, mode, estop, perception, calibration`. |
| `laptop/tests/bridge/test_protocol.py` | Compiles a small C++ probe of the real `protocol.h` and checks that every Python field has the same offset and every struct the same size (rule 9), plus the constants. Falls back to zig's C++ if no system compiler. |
| `laptop/tests/bridge/test_sources.py` | Sources agree: the URDF is up to date against geometry.yaml (runs M1's `gen_urdf.py --check`), the URDF has every wire joint name, the standing height is the zero pose, the wire leg order follows `conventions.md` and calibration, no hand-typed geometry numbers in M5 code. |
| `laptop/tests/bridge/test_system.py` | 12 end-to-end tests on random local ports (virtual robot <-UDP-> bridge <-WebSocket-> test client): link rates and config, arbitration by mode, stale source means no motion, stop always passes and runs once, parameters clamped, watchdog stops the robot when the bridge dies, kinematic robot equals M4's IK, legs move when walking, limit guard keeps every pose inside the limits, no leg jumps, calibration only while idle, recording and replay. |

## `sim/` (virtual robots, replay, camera)

| File | What it does |
|---|---|
| `virtual_robot.py` | `VirtualRobot` plays **M2's robot side**: listens on UDP 4210, sends telemetry to 4211 at about 50 Hz, validates every packet and clamps values, one-shot actions once per counter change, state machine boot, idle, armed, active plus estop, battery model, watchdog (no valid command for `watchdog_timeout_s` is a stable stop and fault `comm_lost`). Two motion models: `FakeMotion` (synthetic) and `KinematicMotion` (M4's `gait.py` + C IK with the limit guard, a pose in a walled **`Arena`** of 1.6 x 1.2 m with one block, so the seven ToF readings are ray-cast). `find_m4_dir()` locates M4's code (env `HEX_M4_DIR`, then `gait/`); `serve()` opens the UDP socket with `hexproto.udp_socket`. `integration/mujoco_robot.py` and the M2 simulator reuse these classes. |
| `replay.py` | Plays a recording back as a fake robot (`python sim/replay.py [file] --loop --speed 2`): sends the recorded telemetry to the bridge with the original timing and ignores the commands. |
| `test_cam.py` | MJPEG test stream (`http://127.0.0.1:8081/stream`, multipart `x-mixed-replace`) in the ESP32-CAM's format; every frame has an `X-Timestamp` header and shows the time so the delay can be measured; CORS open. |

## `demo/` (application and helpers)

| File | What it does |
|---|---|
| `hexplorer_app.py` | Starts bridge + virtual robot + test camera + dashboard in one **pywebview** window (WebView2 on Windows, WebKit on macOS/Linux; browser fallback). Options: `--robot kinematic` (default) `fake` `replay` `none` (the real robot: `--robot-host hexplorer.local --cam http://hexcam.local:81/stream`), `--auto`, `--browser`, `--no-window`, `--no-record`, `--ws-port`, `--http-port`, `--battery-start`, `--battery-drain`. The parts still talk over the real UDP ports and WebSocket, so the dashboard cannot tell a virtual robot from a real one. |
| `auto_stub.py` | Stand-in for M4's behavior: connects to the bridge, reads telemetry, sends `cmd_auto` at 20 Hz (walk forward, turn left when the front ToF sees less than 0.25 m). Only shows the mode switch; the real maze behavior is M4's. |
| `setup_m4.py` | Builds `libhexplorer_motion.so` from `gait/src/kinematics.c` **without CMake or GoogleTest**: generates `hx_geometry.h`, tries `$CC`, `cc`, `gcc`, `clang`, then zig (`ziglang` from pip), and keeps a compiler only if this Python can load the result. |

## `dashboard/` (the web page, no build step)

| File | What it does |
|---|---|
| `index.html` | The page: top bar (state, link, battery, **STOP**), Control card (Arm, mode Remote/Autonomous, drive pad, keys WASD, Space = stop), Gait card (gait type and the sliders), 3D twin (ToF ray checkbox), Camera card, five plots (joint angles per leg, foot paths top and side, gait phase bars, roll and pitch, voltage and current) and a Link table. Loads three.js, urdf-loader and uPlot from `node_modules` through an import map. |
| `app.js` | The logic. Talks only to the bridge over WebSocket 8765; builds sliders from the `config` message (ranges come from `config/`, nothing about the robot typed here); sends `cmd_remote`, `params`, `mode`, actions; keyboard and Gamepad API (A arm, B e-stop, Y mode); draws the plots; shows alerts and the limit warning. |
| `twin.js` | `Twin`: loads M1's URDF, poses it by the 18 commanded angles by joint name plus roll, pitch, yaw and the body height implied by the feet, draws the seven ToF rays from the yaml poses; orbit controls. |
| `video.js` | `MjpegView`: reads the MJPEG stream with `fetch` and its own multipart parser to **measure** resolution, frame rate and delay (from `X-Timestamp`); falls back to a plain `<img>` if the stream refuses `fetch`. |
| `style.css` | Dark theme and layout. |
| `package.json`, `package-lock.json` | Pin the three libraries (three 0.170.0, uPlot ^1.6.32, urdf-loader ^0.13.1) and their hashes (used by `install.py`). `node_modules/` is downloaded and git-ignored. |

## `gait/` ([M4 copy], do not edit)

`geometry.yaml`, `include/hexplorer/kinematics.h`, `src/kinematics.c`, `tools/gen_geometry.py`, `python/{gait,gait_path,hexlib}.py` and a short `README.md`. These are exactly M4's files, so the kinematic robot runs the real M4 code with M5 alone. Not copied: M4's tests, plots, MuJoCo scripts, CMake. The contract test fails if any file here differs from `m4-demo/gait/`.

## Read-only copies

| Path | What it is |
|---|---|
| `interfaces/`, `config/` | The repo's shared contract and config (same files in every module; step height default 0.015 m). |
| `geometry/` | M1's geometry package (same as `m1-demo/geometry/`): the URDF the twin loads, MuJoCo models, meshes, the generators the tests call, reference Python. The contract test checks `models/hexplorer.urdf`, `hexplorer.xml` and `data/ik_test_vectors.csv` against M1's. |
| `data/recordings/` | Created at run time by the recorder; git-ignored. |
