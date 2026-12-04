# integration: file structure (what every file is and does)

Every module folder (`m1-demo` ... `m5-demo`) runs and tests **alone**. This folder is the **only** place that connects them: the combined launcher, the MuJoCo physics robot behind the real UDP protocol, a pristine reference copy of the shared files, and every test that needs more than one module.

It has no module logic of its own. Anything it changes about a module's behavior is done by importing that module's classes and substituting (it never edits `m5-demo/`).

## Tree

```
integration/
├── README.md                          overview, run commands, how the MuJoCo robot is wired, measured results, findings for M5
├── genel_demo.py                      launcher and test dispatcher
├── mujoco_robot.py                    the third virtual robot: M4's gait + MuJoCo physics, behind the real protocol
├── reference/                         pristine copy of main's shared files (what every module's copy is compared with)
│   ├── interfaces/   README.md protocol.h protocol.md conventions.md geometry.yaml calibration.yaml
│   └── config/       README.md network.yaml gait_params.yaml battery.yaml perception.yaml
└── tests/
    ├── test_contract.py               all modules agree, all copies identical (fast)
    ├── test_mujoco_robot.py           5 physics tests behind M5's bridge (real time, about 40 s)
    ├── test_m3_on_m5_bridge.py        4 tests: M3 perception on M5's real bridge and M4's robot
    └── test_m2_behind_m5_bridge.py    4 tests: M2's firmware core behind M5's real bridge
```

## Files

| File | What it does |
|---|---|
| `README.md` | How to run (`genel_demo.py --robot mujoco`, `--m3`, `--robot firmware`, `test-contract`); in the window press Arm, hold W, Space = STOP; a diagram of dashboard to bridge to MuJoCo robot; what is reused from M5 (command validation, state machine, watchdog: `VirtualRobot`) and what is new (the physics); measured results (33/33 M5 tests, 5/5 MuJoCo tests, physics 40.1 mm/s vs 40.0 predicted, dashboard twin 26 Hz); findings for the M5 team (numpy missing from requirements, standing height defined twice, the maze loop not yet behind UDP, servo current still modeled). Note: its "30 mm step height default" finding is now resolved, the default is 15 mm. |
| `genel_demo.py` | The only entry point that puts modules together. **Commands:** `python genel_demo.py [app options]` starts M5's app (`demo/hexplorer_app.py`) on top of the other folders; `test-m1 .. test-m5` run that module's `run_tests.sh`; `test-contract`, `test-mujoco`, `test-m3-bridge`, `test-m2-bridge` run the matching file in `tests/`. **Switches:** `--robot mujoco` (swaps the kinematic robot for the physics robot via `mujoco_robot.install()`), `--robot firmware` (builds `m2-demo/firmware/build/m2_sim`, starts it, and runs the app with `--robot none --robot-host 127.0.0.1`), `--robot fake|replay|kinematic` (as in M5), `--m3` (starts M3's `m3_bridge.py` in a thread), `--auto`. Sets `HEX_M4_DIR` to `m4-demo/gait` and puts M5's `laptop/bridge`, `laptop/common` and `sim` on the import path. |
| `mujoco_robot.py` | **MuJoCo robot behind the real UDP protocol.** `MujocoMotion` extends M5's `KinematicMotion` (so the joint targets are exactly the kinematic robot's: M4's `gait.py` + C IK + limit guard), but sends them to MuJoCo servos and reads roll, pitch, yaw, position and the upside-down flag back **from the physics** (the kinematic robot only estimates them). The physics model is built from `geometry.yaml` by M4's `tools/gen_mujoco.py` (18 servos, 0.216 N*m cap); the arena walls (1.6 x 1.2 m box and one block) are added as boxes so the robot cannot pass them and the ToF rays hit the same walls. Physics 500 Hz, control 50 Hz. Command validation, state machine and watchdog are M5's `VirtualRobot` (unchanged). `install()` registers it; `python mujoco_robot.py` runs it standalone on UDP 4210/4211. Its UDP socket comes from `hexproto.udp_socket()` (Windows-safe). (It builds M4's generated model, not M1's CAD-mesh model.) |
| `reference/interfaces/*` | The shared contract exactly as on `main`. `test_contract.py` compares **every** module's `interfaces/` and `config/` with these. `protocol.h` (message structs), `protocol.md` (ports, rates, rules), `conventions.md` (frames, legs, zero pose, servo mapping), `geometry.yaml` (older draft), `calibration.yaml` (placeholder), `README.md`. |
| `reference/config/*` | `network.yaml` (watchdog), `gait_params.yaml` (ranges and defaults; step height default now 0.015), `battery.yaml` (thresholds), `perception.yaml` (M3's overrides), `README.md`. When you change a shared file, change it here **and in every module** in the same commit. |

## `tests/`

| File | What it checks |
|---|---|
| `test_contract.py` | Cross-module agreement without hardware or a window. Enums: gait, action and state enums are the same in C (`protocol.h`) and Python; M4's gait names are a prefix of the wire enum; feature bits; fault bits identical in M2's `faults.h` and M5's `hexproto.FAULTS` (known gap: bits 7-10 only in M2); leg order same everywhere; tripod groups same in `conventions.md` and the yaml; the PCA boards (left 0x40, right 0x41) and the seven-slot ToF order same in M1, M2, M3; protocol constants in M2's comms; M3's `ahead` kinds are the agreed set and its output has the fields M4 and M5 read. **Copies identical:** every module's `interfaces/` and `config/` equals `reference/` (M3's own `perception.yaml` is the source and is skipped; M4 has no `interfaces/`); `geometry.yaml` is the same file in M1, M2, M3, M4 (`gait/`) and M5; `hexproto.py` identical in M2 and M5; `orientation.h` identical in M2, M3 and M3's sketch folder; M1's URDF/MJCF/CSV identical in M1 and M5; M5's `gait/` copy identical to M4's; M1's zero-pose table uses the same boards and channels as M2's firmware table. |
| `test_mujoco_robot.py` | Real-time tests (bridge, UDP, WebSocket and the physics robot): stands still and level; the ToF sees the physical arena walls; walks forward with real physics at the predicted speed; turns in place and telemetry yaw follows the physics; stop and the watchdog still work with physics. |
| `test_m3_on_m5_bridge.py` | M3's client on M5's real bridge and M4's kinematic robot: reads real telemetry (left wall 0.898 m, right 0.297 m, flat floor `clear`); floor is clear at M5's default stance and at M4's stance; **without** the stance compensation the flat floor looks like a ledge (a control test); M3 goes `unknown` when telemetry stops. |
| `test_m2_behind_m5_bridge.py` | M2's firmware core (`m2_sim`) behind M5's real bridge: link rates, arming, walking, e-stop and resume (including link loss under 1 s and the dashboard e-stop in 31 ms), garbage packets do not disturb the robot, battery warning then cutoff, missing sensors and servo driver. The same cases run against a stand-in bridge inside `m2-demo` alone. |

## Run

```
~/venvs/genel-demo/bin/python genel_demo.py --robot mujoco --m3     # app window, physics robot, perception
~/venvs/genel-demo/bin/python genel_demo.py test-contract           # fast, run it after touching any shared file
~/venvs/genel-demo/bin/python genel_demo.py test-mujoco             # real-time physics tests (about 40 s)
cd .. && ./preflight.sh --full                                      # everything: each module alone, then together
```
