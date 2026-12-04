# m2-demo: file structure (what every file is and does)

M2 = electronics, firmware and safety. This folder is the **robot-side firmware** for the ESP32 DevKit, in a form that also runs on the PC:
- the **core** (UDP validation, state machine, safety, joint angle to servo pulse) is plain C++17 with no Arduino headers, so it is unit tested on the PC and also runs as a **UDP server** (`m2_sim`) with a fake hardware layer;
- the **ESP32 layer** (`src/esp32/`: PCA9685, VL53L0X, MPU6050, INA226, Wi-Fi, two cores) is only **compiled** against Arduino stubs (`-Werror`). It has **never run on a board**.

Runs and tests **alone**: `PY=~/venvs/genel-demo/bin/python ./run_tests.sh` (about 20 s to 1 min). Together with the other modules: `integration/` (`--robot firmware`, `test-m2-bridge`).

Legend: **[RO]** read-only copy kept identical across modules (checked by `integration/tests/test_contract.py`), **[GEN]** generated, not committed (the Makefile makes it), **[M3]** M3's file (copy), **[M2]** M2's own source.

## Tree

```
m2-demo/
├── README.md                       (Turkish) design, state machine, safety rules, how to run, open questions for the team
├── run_tests.sh                    C++ unit tests + UDP end-to-end test
├── tools/gen_tables.py             calibration + geometry + config -> firmware/src/generated/hex_tables.h
├── firmware/
│   ├── Makefile                    host builds: unit tests (build/test_core) and simulator (build/m2_sim)
│   ├── platformio.ini              the real ESP32 build (PlatformIO)
│   ├── .gitignore
│   ├── src/
│   │   ├── hal/        hal.h  servo_out.h  servo_out.cpp
│   │   ├── comms/      comms.h  comms.cpp  seqlock.h
│   │   ├── fsm/        controller.h  controller.cpp
│   │   ├── safety/     safety.h  safety.cpp  faults.h
│   │   ├── motion/     motion.h
│   │   ├── estimation/ orientation.h                  [M3] copy
│   │   ├── generated/  hex_tables.h                   [GEN] not in git
│   │   ├── esp32/      main.cpp  hal_esp32.h  hal_esp32.cpp  udp_link.h  udp_link.cpp  pins.h
│   │   └── host/       mock_hal.h  mock_hal.cpp  sim_main.cpp
│   └── test/
│       ├── test_core.cpp           781 C++ checks
│       ├── test_firmware_udp.py    pytest: table, compile, simulator behind a stand-in bridge
│       └── stubs/                  fake Arduino libraries (Arduino.h Wire.h WiFi.h WiFiUdp.h ESPmDNS.h VL53L0X.h Adafruit_PWMServoDriver.h)
├── laptop/common/hexproto.py       [identical to m5-demo's] Python mirror of protocol.h (used by the tests as the "bridge")
├── interfaces/                     [RO] shared contract (protocol.h, protocol.md, conventions.md, geometry.yaml, calibration.yaml, README.md)
├── config/                         [RO] network.yaml, gait_params.yaml, battery.yaml, README.md
└── geometry/                       [RO] geometry.yaml + python/hexplorer_kinematics.py (M1's v1 and reference kinematics)
```

## Top level

| File | What it does |
|---|---|
| `README.md` | The M2 document (Turkish). Explains the two-core design (core 1 = 50 Hz control task, core 0 = Wi-Fi/UDP handing over only the newest command through a seqlock); one tick order (latest command, state machine, motion step, joint limits, rate limit, **servo write first**, then sensors, then telemetry); the states `boot, idle, armed, active, fault, estop`; link-loss behaviour (0.5 s with no valid command sets `comm_lost`, `stop` goes to the motion library, joints return to the stand pose at most 5 rad/s; measured 760 ms in the unit test, 549 ms end to end, promise 1000 ms); the three e-stop paths (button GPIO4, dashboard `stop` action, battery cutoff); the battery filter; missing-hardware behaviour; the fault-bit table; how to run; steps before the first real power-up; and 7 open points for M1/M3/M4/M5 (2S vs 3S battery, MG90S vs MG996R, `stop` = e-stop, fault bits 7-10, step entry point for M4, M3's yaw, what is not done). |
| `run_tests.sh` | (1) `make test` in `firmware/` (781 checks), (2) `pytest firmware/test` (UDP end to end). Needs g++, make, python3 with pyyaml, numpy, pytest. |
| `tools/gen_tables.py` | Generates `firmware/src/generated/hex_tables.h` from `interfaces/calibration.yaml` (board, channel, offset, direction, pulse limits, centre, us/rad), `geometry/geometry.yaml` (joint limits and the coupled femur/tibia table), `config/gait_params.yaml` (the ranges the robot clamps to), `config/network.yaml` (watchdog timeout), `config/battery.yaml` (per-cell thresholds; the pack size comes from `--cells`, 2S by default), and M1's reference kinematics (stand pose and foot positions for the stub motion). `--check` exits 1 if the header is stale. Nothing is typed by hand in the C++. |

## `firmware/` build files

| File | What it does |
|---|---|
| `Makefile` | Host build with `g++ -std=gnu++17 -Wall -Wextra -Werror`. Targets: `test` (builds and runs `build/test_core`), `build/m2_sim` (the UDP simulator), and the table generation via `PYTHON=`. `CORE` = comms, safety, servo_out, controller, mock_hal. |
| `platformio.ini` | The real board build: `esp32dev`, Arduino framework, C++17, `build_src_filter` excludes `host/`, libraries (`adafruit/Adafruit PWM Servo Driver Library`, `pololu/VL53L0X`; the MPU6050 and INA226 are driven directly over I2C in `hal_esp32.cpp`). Links `../gait/include` (M4 is not in this demo folder). |
| `.gitignore` | `build/`, `__pycache__/`, `.pytest_cache/`. |

## `firmware/src/` core (plain C++17, tested on the PC)

| File | What it does |
|---|---|
| `hal/hal.h` | The hardware-layer interface `HexHal` (18 servo outputs, output-enable, IMU, 7 ToF, power sensor, e-stop pin, LED, buzzer) and the sample structs (`HexImuSample`, ...). `HEX_SERVOS = 18`. The ESP32 and the mock implement it. |
| `hal/servo_out.h/.cpp` | Joint angle (rad) to servo pulse and PCA9685 ticks: `pulse_us = center_us + direction * (q + offset) * us_per_rad`, clamped to the servo's pulse limits. Joint limits (including the **coupled femur/tibia table**) are enforced **here**, whatever the gait sends. Constants: 4096 ticks per 50 Hz period (20000 us). |
| `comms/comms.h/.cpp` | `HexComms`: robot side of the UDP link. Validates every packet (magic, version, type, exact length, NaN/inf, invalid enum), clamps numbers to the `gait_params.yaml` ranges, drops stale/duplicate `seq` (and accepts a restarted `seq` after the link was lost), keeps only the **latest** command. Result codes `HexRx::{OK, SHORT, MAGIC, VERSION, TYPE, LENGTH, BAD_VALUE, STALE}`. `onPacket` runs on the network core. |
| `comms/seqlock.h` | `SeqLock<T>`: one writer, one reader on different cores; the reader always gets a whole value and never blocks the writer (sequence counter, odd = writing). |
| `fsm/controller.h/.cpp` | `HexController`: the control task and state machine. One `tick()`: latest command, state transitions (`idle` OE off and no pulses; `armed` goes to the stand pose, pulses first then OE one tick later, 0.5 s settle; `active` runs motion; `estop`/`fault` OE off), watchdog, motion step, joint limits and 5 rad/s rate limit, **servo write before sensors**, sensor reads (IMU every tick, ToF every 8 ticks, power in turn), calibration packet handling (only in `idle`: one servo to a raw angle for 3 s), telemetry snapshot. Missing sensors become fault bits and the robot keeps working. |
| `safety/safety.h/.cpp` | `BatteryMonitor` (first-order filter of 2 s so load sag does not trip it; warning with hysteresis of 0.2 V; cutoff **latches** until reboot) and the e-stop input filter (3 ticks). |
| `safety/faults.h` | `HexFault` bit values for telemetry `faults`: bits 0-6 are the M5 demo's proposal used unchanged (`comm_lost, joint_limit, battery_warning, battery_cutoff, estop, ik_unreachable, limited`), bits 7-10 are M2's additions (`imu_missing, power_missing, tof_missing, servo_driver`). To be agreed and moved to `protocol.h`. |
| `motion/motion.h` | Entry point the firmware expects from M4's library: `HexMotionOut step(command, dt, stop)` giving 18 angles, foot positions, phase, swing mask. Contains `StubMotion` (stands still; on a walk command sweeps all femurs by +-0.2 rad, bench test only) until M4's library is linked. |
| `estimation/orientation.h` | **[M3]** M3's complementary filter (roll, pitch, upside-down flag); identical to M3's file (checked). |
| `generated/hex_tables.h` | **[GEN]** servo table, limits, config ranges, stand pose. Not committed. |

## `firmware/src/esp32/` (only compiled, never run on a board)

| File | What it does |
|---|---|
| `main.cpp` | Arduino `setup()/loop()`. Core 1: the 50 Hz control task (latest command, state machine, motion, servo write, one sensor read). Core 0 is started by `startNetwork`. |
| `hal_esp32.h/.cpp` | `HexHal` for the real parts: two PCA9685 boards (via the Adafruit library), 7 VL53L0X (addressed one at a time with XSHUT at every boot), MPU6050 (gyro bias averaged at boot, 44 Hz low-pass), INA226 power sensor, output-enable pin, e-stop pin, LED, buzzer. |
| `udp_link.h/.cpp` | `startNetwork(comms, ctrl)`: Wi-Fi, mDNS name `hexplorer.local`, UDP 4210 in, telemetry on UDP 4211 at about 50 Hz. Only hands commands to `HexComms` and reads the telemetry snapshot; never touches servos. Needs `secrets.h` (WIFI_SSID, WIFI_PASS), which you create and never commit. |
| `pins.h` | The pin map. **Proposed by M2, to be confirmed by M1's harness:** SDA 21, SCL 22 (400 kHz), PCA9685 OE 27 (needs an external 10 k pull-up), e-stop button 4 (to GND, `INPUT_PULLUP`, active low), buzzer 25, LED 2, the seven VL53L0X XSHUT pins 13, 14, 16, 17, 18, 19, 23 (sensor of slot i gets I2C address 0x30 + i), MPU6050 0x68, INA226 0x44, shunt 2 mOhm (**estimate**). Avoids the boot-strapping and flash pins. |

## `firmware/src/host/` (PC only)

| File | What it does |
|---|---|
| `mock_hal.h/.cpp` | `MockHal`: scripted sensors and a record of every servo and output-enable call. Used by the unit tests and the simulator. |
| `sim_main.cpp` | `m2_sim`: the same firmware core as a UDP server with real sockets and the mock hardware. Options `--port`, `--tele-port`, `--no-pca`, `--no-imu`, `--no-ina`, `--vbat-script "sec:volts,..."` (inject a battery curve). Lets M5's app talk to the M2 core with `--robot firmware`. |

## `firmware/test/`

| File | What it does |
|---|---|
| `test_core.cpp` | 781 checks on the host: calibration maths, joint limits and the coupled table, packet validation, seq handling, SeqLock across two threads, state transitions, arm order, link loss from the worst pose, battery and its filter, e-stop from every state, calibration packet, tick order (servo write before sensors), telemetry content, missing hardware. Controllable clock. |
| `test_firmware_udp.py` | pytest, no other module needed. (1) generated table is up to date; (2) runs `make test`; (3) compiles the ESP32 sources against `stubs/` with `-Werror`; (4) runs `m2_sim` and talks to it through an 80-line **stand-in bridge** using `laptop/common/hexproto.py`: telemetry 50 Hz, commands 20 Hz, arm, walk, link loss under 1 s then resume, dashboard e-stop in 31 ms, 400 garbage packets (random, truncated, long, NaN), battery warning and cutoff, missing sensors and servo driver. About 1 minute (battery test is real time). |
| `stubs/*.h` | One-screen fake headers (`Arduino.h`, `Wire.h`, `WiFi.h`, `WiFiUdp.h`, `ESPmDNS.h`, `VL53L0X.h`, `Adafruit_PWMServoDriver.h`) so the ESP32 files compile on a PC. |

## Other folders (copies)

| Path | What it is |
|---|---|
| `laptop/common/hexproto.py` | Python mirror of `protocol.h`: field lists, `pack/unpack/decode`, `default_command`, `fault_names`, and `udp_socket()` (turns off the Windows UDP connection-reset error). **Must be byte-identical to `m5-demo/laptop/common/hexproto.py`** (contract test). |
| `interfaces/` | **[RO]** the shared contract: `protocol.h`, `protocol.md`, `conventions.md`, `geometry.yaml` (older draft), `calibration.yaml` (placeholder: all offsets 0, 500-2500 us, direction +1), `README.md`. |
| `config/` | **[RO]** `network.yaml` (watchdog timeout, rates), `gait_params.yaml` (the five parameters' min/max/default; step height default 0.015 m), `battery.yaml` (per-cell warning 3.6 V and cutoff 3.4 V), `README.md`. |
| `geometry/` | **[RO]** `geometry.yaml` (M1 v1) and `python/hexplorer_kinematics.py` (M1's reference kinematics, used by `gen_tables.py`). |

## What is real and what is not

- Tested: the core on the PC (781 checks), the simulator behind a stand-in bridge, and behind M5's real bridge (`integration`, 10 tests).
- Not done: running on a real ESP32, PCA9685, VL53L0X, MPU6050 or INA226; M4's library is not linked in (the stub stands still or sweeps); the camera (`firmware-cam/`); ToF reflex and IMU levelling (motion library's job); OTA; telemetry `yaw` (always 0).
