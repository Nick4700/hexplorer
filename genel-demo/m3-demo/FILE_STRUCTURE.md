# m3-demo: file structure (what every file is and does)

M3 = perception. Two kinds of content live here:
- **Ahmet's M3 code (PR #2)**, moved into the repo layout: `laptop/perception/`, `firmware/src/estimation/orientation.h`, `tools/perception/`, `laptop/tests/perception/`, `config/perception.yaml`, `firmware/test/estimation/`. Its logic was changed only for the bug fixes listed in `FIXES.md`.
- **Ali's demo parts** (`demo/`, the docs, `run_tests.sh`): ESP32 sketches for M3 demo 1 (IMU tilt/flip) and demo 3 (wall distance and angle from two ToF sensors), a live wall reader, the bridge program that feeds M5's real telemetry to M3, and 118 hardware-free tests.

Runs and tests **alone**: `PY=~/venvs/genel-demo/bin/python ./run_tests.sh`. With the real M5 bridge and M4 robot: `integration` (`test-m3-bridge`, `--robot mujoco --m3`). **The sketches were never run on real hardware.**

Legend: **[RO]** read-only copy identical across modules, **[PR2]** Ahmet's code, **[demo]** Ali's addition.

## Tree

```
m3-demo/
├── README.md  DEMO_GUIDE.md  FIXES.md  STUDY.md  STUDY_TR.md
├── run_tests.sh
├── config/
│   ├── perception.yaml                 [PR2+fix] M3 overrides (climb limit 26 mm, warm-up, smoothing, goal marker)
│   ├── network.yaml  gait_params.yaml  battery.yaml  README.md     [RO] shared config
├── firmware/
│   ├── src/estimation/orientation.h    [PR2] roll/pitch/upside-down filter for the ESP32
│   └── test/estimation/orientation_test.cpp
├── laptop/
│   ├── perception/                     [PR2] the perception package
│   │   ├── __init__.py  __main__.py  adapters.py  config.py  orientation.py
│   │   ├── pipeline.py  terrain.py  vision.py  README.md
│   └── tests/perception/               [PR2] tests and fixtures
│       ├── test_m3.py  test_standalone.py
│       ├── geometry.example.yaml  imu.example.csv  telemetry.example.jsonl
├── tools/perception/
│   ├── generate_test_inputs.py         synthetic ArUco images, JSONL, CSV
│   └── orientation_cli.cpp             command-line front end of orientation.h
├── demo/                               [demo]
│   ├── mega/mega_sensors/              mega_sensors.ino  mpu6050_si.h   (CURRENT bench: Arduino Mega + MPU6050 + 1 VL53L0X)
│   ├── esp32/cam_snapshot/             cam_snapshot.ino                 (CURRENT bench: ESP32-CAM Wi-Fi snapshot)
│   ├── mega_bench.py                   laptop side of the current bench
│   ├── esp32/imu_tilt/                 older ESP32 demo 1: imu_tilt.ino  mpu6050_si.h  orientation.h (copy)
│   ├── esp32/two_tof_wall/             older ESP32 demo 3: two_tof_wall.ino
│   ├── m3_bridge.py                    feeds M5's real telemetry to M3
│   ├── two_tof_wall.py                 older: live wall distance and angle reader
│   └── tests/                          test_m3_demo.py  test_m3_fixes.py  test_m3_bridge_standalone.py  test_m3_mega.py  arduino_stubs/
├── interfaces/                         [RO] protocol.h protocol.md conventions.md geometry.yaml calibration.yaml README.md
└── geometry/geometry.yaml              [RO] M1 v1 geometry
```

## Documents and runner

| File | What it does |
|---|---|
| `README.md` (Turkish) | Which parts were added to PR #2 and how to run demo 1 (MPU6050 tilt: wiring 3V3/GND/SDA 21/SCL 22/AD0 to GND, keep still for 2 s while the gyro zero is measured, flip flag turns on at about 120 degrees and off at about 100 degrees for hysteresis) and demo 3 (two VL53L0X: XSHUT on GPIO25 front and GPIO26 rear, give the baseline in metres, output `dist` is the perpendicular distance from the middle of the two sensors and `angle` is 0 when parallel). Also the bridge link and 4 points for the team (PR #2's bridge loop reads the old schema; two standing-height definitions; sensor height 44.6 mm vs a 35 mm step; one README sentence is wrong). |
| `DEMO_GUIDE.md` | Demo script for presenting M3. |
| `FIXES.md` | The tester's bugs and their fixes with the file changed: (1) bridge mode answered `unknown` to every real packet (now `normalize_telemetry`); (2) a 50-80 mm step read `climb_candidate`; (3) 20-40 mm steps read `clear` (now `go_around`); (4) far or tiny ArUco marker position was 0.5 m wrong; (5) climb limit was 35 mm but the robot climbs 26 mm (`climb_limit_m`). Plus weak points (filter warm-up, wall-angle smoothing) and the finding why a low step cannot be told from the face of a taller one with one angled beam. |
| `STUDY.md` / `STUDY_TR.md` | Learning notes and professor questions (English / Turkish). |
| `run_tests.sh` | (1) builds and runs the C++ orientation test, (2) builds `build/orientation_cli.exe` (the exact name Ahmet's C++/Python parity test looks for; without it that test skips silently), (3) runs Ahmet's unittest suite and the demo tests with pytest. Needs g++, python3 with numpy, opencv-contrib-python, pyyaml, websockets, pytest. |

## `laptop/perception/` (the perception package)

| File | What it does |
|---|---|
| `__init__.py` | Exports `load_config`, `OrientationEstimator`, `PerceptionPipeline`, `Terrain` (and `GoalMarker`). |
| `config.py` | `load_config(geometry_path, m3_config_path)`: reads M3's example geometry, **M1's CAD v1 `geometry.yaml`** (`_from_m1_cad_v1`) or the draft `interfaces/geometry.yaml` (`_from_interfaces_draft`), merges overrides from `config/perception.yaml`, and computes H, L, the seven ToF poses and camera data. |
| `terrain.py` | `Terrain`: the core classifier from the seven ToF slots. `filter()` median of the last readings with a warm-up; `wall()` distance and angle of a side wall from the front/rear sensor pair; `update()` returns `{ahead: {kind, distance_m, height_m, ledge}, walls: {left, right}}` where `kind` is `clear`, `climb_candidate`, `go_around`, `crawl_candidate`, `ledge_candidate` or `unknown` (always `unknown` when the robot is upside down). Compensates body roll/pitch; smooths the wall result. |
| `vision.py` | `GoalMarker`: finds an ArUco marker (OpenCV) in a frame or image file, returns id and the marker centre in body coordinates; rejects markers under 15 px or beyond 1.8 m. |
| `orientation.py` | `OrientationEstimator`: Python port of `orientation.h`, so the laptop can test the same filter and the parity test can compare C++ and Python. |
| `adapters.py` | Turns any input into the standard form: `normalize_telemetry` (the real `protocol.h` field names `tof_mm`, `roll`, `pitch`, 0/1 flags, or M3's own JSON), ToF in metres or millimetres, IMU samples, quaternion to attitude, and `iter_mujoco_csv` (M1's `demo_mujoco.py` CSV). |
| `pipeline.py` | `PerceptionPipeline`: combines ToF terrain, IMU orientation and optional ArUco vision into one `perception` message (`topic: perception`; data: `ahead`, `walls`, `orientation`, `marker`). `process_packet()` is what the bridge client calls; `unknown_packet()` is the safe default. |
| `__main__.py` | `python -m laptop.perception`: command-line modes `--once`, `--stdin`, `--replay` (JSONL or MuJoCo CSV), `--vision-only`, and the WebSocket bridge client `bridge_loop` (WebSocket client with a camera thread; PR #2's version expects the old field names `tof_m`, `roll_rad`, `upside_down` as bool, which is why `demo/m3_bridge.py` exists). |
| `README.md` (Turkish) | Ahmet's description of the package, the file table, how to run each standalone mode. |

## `laptop/tests/perception/` and `firmware/test/` (Ahmet's tests)

| File | What it does |
|---|---|
| `test_m3.py` | Unit and bridge tests: 1 L and 30% H limits, invalid readings, wall geometry and filter, correct/wrong ArUco id, sample MJPEG video, WebSocket timeout, M1/interfaces geometry adaptation. |
| `test_standalone.py` | The standalone modes and the C++-vs-Python orientation parity (needs `build/orientation_cli.exe`). |
| `geometry.example.yaml` | Test fixture geometry (H 0.25 m, L 0.30 m, six example ToF poses). |
| `imu.example.csv` | 38 lines of raw IMU samples for the orientation tests. |
| `telemetry.example.jsonl` | 4 telemetry lines; replay gives `clear`, `climb_candidate`, `unknown` (upside down), `crawl_candidate`, `go_around`. |
| `firmware/test/estimation/orientation_test.cpp` | C++17 test of `orientation.h`; prints `Orientation: PASS`. |
| `firmware/src/estimation/orientation.h` | `Orientation` filter: `update(accel, gyro, dt, attitude)` with `Vector3` inputs gives `Attitude{roll_rad, pitch_rad, upside_down}`; the flag turns on when the up vector's z is below -0.5 and off above -0.174 (hysteresis); header-only, runs on the ESP32. **The same file is in `m2-demo/firmware/src/estimation/` and `demo/esp32/imu_tilt/`** (checked). |

## `config/` and `tools/`

| File | What it does |
|---|---|
| `config/perception.yaml` | `m3:` overrides: `height_tolerance_m` 0.006, `level_limit_rad` 0.05, **`climb_limit_m` 0.026** (what M4 measured the robot can climb), `warmup_samples` 3, `wall_smoothing` 0.5, `goal_marker` id 7 and camera settings. |
| `tools/perception/generate_test_inputs.py` | Writes synthetic inputs: ArUco PNGs, `protocol.h`-style JSONL, IMU+ToF JSONL and a MuJoCo-style CSV. `run_tests.sh` and preflight use it (`demo/samples/`, git-ignored). |
| `tools/perception/orientation_cli.cpp` | C++17 command-line tool: feeds CSV, `stdin` or one sample to `orientation.h` and prints roll, pitch and the flag. |

## `demo/` (Ali's additions)

| File | What it does |
|---|---|
| `mega/mega_sensors/mega_sensors.ino` | **Current bench, Arduino Mega 2560.** Reads one MPU6050 (I2C pins 20/21, address 0x68) and one VL53L0X (0x29) on the same bus, measures the gyro zero in the first 2 s, and prints `t_ms:..,tof_mm:..,ax..az (m/s^2),gx..gz (rad/s)` 20 times a second. No M3 maths on the board (AVR cannot run `orientation.h`); the laptop does it. |
| `mega/mega_sensors/mpu6050_si.h` | Byte-identical copy of `esp32/imu_tilt/mpu6050_si.h` (a sketch folder needs its own); a test compares them and compiles the sketch with `-std=gnu++11`, the AVR C++ level. |
| `esp32/cam_snapshot/cam_snapshot.ino` | **Current bench, ESP32-CAM (AI-Thinker).** Wi-Fi web server: `GET /capture` returns one 320 x 240 JPEG. Fill in `WIFI_SSID` / `WIFI_PASSWORD`. Not wired to the Mega (shares 5 V/GND only). **Not compiled here** (no ESP32 board package); only text checks in a test. |
| `mega_bench.py` | **Current bench, laptop side.** Reads the Mega lines (`--port`, `--source stdin`, or `--source sim`), optionally pulls camera pictures (`--cam URL`) or one file (`--image`), and runs M3's `PerceptionPipeline` with the single ToF in slot 1 (`front_low`) of the real `geometry/geometry.yaml` + `config/perception.yaml`. Prints roll, pitch, upside-down, `obstacle (go_around)` with distance or `clear to L` (deliberately not M3's `clear`), and the marker bearing/range. A gap of more than 0.25 s or a clock reset restarts the filter. |
| `tests/test_m3_mega.py` | 31 tests of the current bench: both sketches' text and the Mega sketch compile, the line format, tilt and flip chain, obstacle logic and median, gap reset, the stdin path, marker in a 320x240 picture (hand-checked 0.384 m), marker bearing sign, and a JPEG fetched from a local fake camera. |
| `esp32/imu_tilt/imu_tilt.ino` | **Older ESP32 demo 1** (not the current bench). Reads an MPU6050 (4 wires, no extra library, raw I2C), measures the gyro zero in the first 2 s, runs `orientation.h`, prints `roll_deg`, `pitch_deg`, `flipped` (100 or 0) for the Serial Plotter at 115200. |
| `esp32/imu_tilt/mpu6050_si.h` | Raw MPU6050 numbers to SI units (+-4 g = 8192 LSB/g, +-500 dps = 65.5 LSB per deg/s). Pure maths, tested on the PC. |
| `esp32/imu_tilt/orientation.h` | Copy of M3's filter next to the sketch (Arduino sketches need it in their own folder). |
| `esp32/two_tof_wall/two_tof_wall.ino` | **Older ESP32 demo 3** (not the current bench). Two VL53L0X on one I2C line with XSHUT pins to give them different addresses; prints the two distances (the angle is computed on the laptop because M3's maths is there). Needs Pololu's VL53L0X library. |
| `two_tof_wall.py` | Reads those lines from a serial port, stdin or a built-in simulation (`--source sim`), places the two sensors as the left side pair of M3's geometry (x = +-baseline/2) and prints `dist` and `angle` live using M3's own `Terrain.wall`. |
| `m3_bridge.py` | The M3 program on M5's bridge: reads real telemetry, runs `PerceptionPipeline` through the adapters, publishes `perception`. Differs from PR #2's loop in two ways: handles the real telemetry names, and reads the actual body height from the feet so a flat floor is not seen as a ledge at M5's default stance. Started by `genel_demo.py --m3`. |
| `tests/test_m3_demo.py` | Demo tests (with the other two demo test files: 77 in total per the README): sketches compile with `-Werror`, raw numbers to angle chain, flip hysteresis, two-sensor wall maths (3 baselines x 3 distances x 7 angles), `two_tof_wall.py`. |
| `tests/test_m3_fixes.py` | Regression tests (41 per FIXES.md) for the five bugs and weak points (an approach simulator ray-casts the three front beams against a step with M1's real sensor positions). |
| `tests/test_m3_bridge_standalone.py` | `m3_bridge.py` against a stand-in WebSocket bridge that sends telemetry for a robot in a 1.6 x 1.2 m arena (left wall 0.90 m, right 0.30 m, front 0.80 m); 4 checks. |
| `tests/arduino_stubs/` | `Arduino.h`, `Wire.h`, `VL53L0X.h` fake headers to compile the sketches on the PC. |

## Copies

`interfaces/` and `config/{battery,gait_params,network}.yaml, README.md` (step height default 0.015) and `geometry/geometry.yaml` are **read-only copies**; `config/perception.yaml` is M3's own and is the only file in `config/` that differs.

## Test numbers

Ahmet's own 14 tests + the C++ test, Ali's demo tests (149 in total: the 41 regression tests, the standalone bridge test and the 31 Mega-bench tests); on the real bridge and the physics robot: 25 `perception` packets per second, left wall 0.898 m (true 0.90), right wall 0.297 m (true 0.30).
