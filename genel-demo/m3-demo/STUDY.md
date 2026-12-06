# Study notes: M3 perception (detailed)

Turkish version: `STUDY_TR.md`. Demo script: `DEMO_GUIDE.md`. Hardware demos (ESP32 wiring): `README.md`.

How to use this file: Part A explains the ideas, Part B walks through the code file by file, Part C is the results and
the honest limits, Part D is a list of questions a professor could ask, with answers, Part E is a learning plan and
Part F a glossary. Read A to C once, then practice D out loud. The numbers were measured with the code in this folder
(geometry v1 from M1); re-run the commands in `DEMO_GUIDE.md` to check them.

M3's own code is Ahmet's PR #2 (`laptop/perception/`, `firmware/src/estimation/`), copied unchanged. The pieces
around it (ESP32 sketches, the two-sensor wall meter, the connection to M5's bridge, the tests) are in this folder.

---------------------------------------------------------------------------------------------------

# PART A: THE IDEAS

## A1. What M3 is and what the demo proves
M3 is the "eyes and inner ear" of the Hexplorer hexapod. It turns raw sensor numbers into a few facts the other modules
can use. The four promises (module documentation):

| Promise | Meaning | Where |
|---|---|---|
| P1 | Obstacles and steps ahead, within 1 L (one body length) | `terrain.py` |
| P2 | Walls at the sides: distance and angle | `terrain.py` (`Terrain.wall`) |
| P3 | Orientation (roll, pitch) and an upside-down flag | `orientation.h` (ESP32), `orientation.py` (laptop) |
| P4 | ArUco goal marker: where is it, relative to the body | `vision.py` |

No robot exists yet. The demo shows each promise working alone:

| Demo | What it shows | Needs |
|---|---|---|
| 1 | Tilt and upside-down from an IMU | Arduino Mega + MPU6050 (`mega_bench.py`), or the computer-only chain |
| 2 | Obstacle classes from the seven ToF distances | computer only |
| 3 | Wall distance and angle from two ToF sensors (older ESP32 bench; the current bench has one ToF, see below) | ESP32 + 2 x VL53L0X (or `--source sim`) |
| 4 | ArUco marker position | computer only (a PNG) |
| + | Everything live, inside the full app | `genel_demo.py --robot mujoco --m3` |

## A2. The sensors, in 60 seconds
- **Seven ToF sensors** (VL53L0X, time of flight: a tiny laser measures the time light takes to go to a surface and back).
  Range up to 1.2 m, accuracy about +-3 mm, a cone of about 25 degrees (not a thin line). Slot order is fixed
  (manual 5.3) and is the same in M1's yaml, M2's firmware and M3's code (checked by `../integration/tests/test_contract.py`):

  | Slot | 0 | 1 | 2 | 3 | 4 | 5 | 6 |
  |---|---|---|---|---|---|---|---|
  | Name | front_high | front_low | front_angled (30 deg down) | left_front | left_rear | right_front | right_rear |

  (Older drafts and one comment in M2 called slot 2 `front_mid`; M1's v1 yaml says `front_angled`. The wire carries only the slot number.)
- **IMU** (MPU6050): 3-axis accelerometer (m/s^2) and 3-axis gyroscope (rad/s).
- **Camera** (ESP32-CAM): 320 x 240 images, used only on the laptop.
- Body frame: x forward, y left, z up. Roll + = right side down, pitch + = nose down (M3/M5 convention).
- **H** = standing height (live value with v1: 116.6 mm), **L** = body length (203 mm). "1 L" = 203 mm.

## A3. Orientation (P3): where is "up"?
The IMU gives two imperfect signals:
- the **accelerometer** measures gravity, so it says which way is down, but it is noisy and gets fooled when the robot accelerates (every leg step shakes it);
- the **gyroscope** measures rotation speed, smooth and fast, but adding it up (integration) **drifts**.

M3 combines them in a **complementary filter**. It tracks one vector, `up` (the world's up direction, written in body coordinates):
1. **Predict with the gyro.** Rotate `up` by the angle `|gyro| * dt` around the gyro axis (Rodrigues rotation formula).
2. **Correct with the accelerometer.** Pull `up` towards the measured gravity direction by `gain = dt / (0.35 + dt)`. This is a time constant of 0.35 s: the gyro rules the fast part, gravity fixes the slow drift.
3. **Only trust the accelerometer when its length is about 1 g**: 7.8 to 11.8 m/s^2. When the robot is being shaken, the sample is ignored for the correction.
4. **Reject bad samples**: not finite, `dt <= 0` or `dt > 0.25 s`. The first valid gravity sample initialises `up`.
5. Output: `roll = atan2(up_y, up_z)`, `pitch = atan2(-up_x, hypot(up_y, up_z))`.

**Upside-down flag with hysteresis.** `up_z < -0.5` (about 120 degrees of tilt) turns it on; `up_z > -0.174` (about 100 degrees) turns it off. Two different thresholds mean the flag does not flicker while the robot rocks near the limit. Roll and pitch alone cannot do this: past 90 degrees roll and pitch are ambiguous, but the `up` vector is not.

The same algorithm exists twice: `firmware/src/estimation/orientation.h` (C++17, runs on the ESP32, no I2C inside, M2 feeds it samples) and `laptop/perception/orientation.py` (Python, for tests and replay). A test checks that they give the same answers.

On the ESP32 sketch (demo 1): `mpu6050_si.h` converts raw 16-bit counts to SI units (accelerometer +-4 g = 8192 counts per g, gyro +-500 deg/s = 65.5 counts per deg/s), and the first 2 seconds measure the gyro zero point (the bias), so **keep the board still at start**.

## A4. Obstacles and steps ahead (P1)
Three ToF sensors look forward: `front_high` (horizontal, high), `front_low` (horizontal, low) and `front_angled` (30 degrees down). `Terrain.update` classifies what is ahead into one of six kinds (`ahead.kind`):

| Kind | Meaning | Rule (short) |
|---|---|---|
| `clear` | nothing within 1 L | high and low both valid, both farther than L |
| `go_around` | wall or something too big | both near; or one near but the safe-to-pass test fails; or only the angled beam sees something (low step: it can be a top or the face of a taller step) |
| `climb_candidate` | a step the legs can climb | only the low beam is near, the high beam is free beyond L, and the estimated height is at most the climb limit (`climb_limit_m` in `config/perception.yaml` = 26 mm, what M4's robot can climb; default 30% of H). The angled ray must land on the step top, behind the riser |
| `crawl_candidate` | an overhang to go under | only the high beam is near, the low beam is clear, and the lower edge of the high beam's cone is above 60% of H plus a tolerance |
| `ledge_candidate` | the floor drops away | the down ray reads lower than the floor by more than the tolerance, and the low beam sees nothing |
| `unknown` | cannot tell | missing or invalid data, or the robot is upside down |

**Step height estimate.** The down-angled ray hits the riser or the top of the step. With the sensor at height `z`, angle `a` (30 degrees plus the body pitch) and reading `d`: `height = z - d * sin(a)`. A step is accepted only if the hit point `x = x_s + d cos(a)` is at or behind the riser seen by the low beam. This is used only when the robot is level (roll and pitch under 0.05 rad, about 2.9 degrees), because a tilted body changes the ray.

**Why "candidate"?** One ray cannot measure the width or the depth of an obstacle. M3 says "this looks climbable"; M4's behavior and the operator decide.

**Distances and filtering.** Each slot keeps the last three readings and uses the **median** (a spike is removed; a real change shows up after 2 samples). "Out of range" (the sensor saw nothing within 1.2 m) is kept separate from "invalid" (no reading): out of range is useful information (the way is free), invalid is not.

**Tolerance** `0.006 m` (`config/perception.yaml`): below this, a height difference is noise.

## A5. Walls (P2)
A side pair (front and rear sensor on the same side) gives two points on the wall. For the left pair, with sensor positions `(x_f, y_f)`, `(x_r, y_r)` and readings `d_f`, `d_r`:
the wall points are `(x_f, y_f + d_f)` and `(x_r, y_r + d_r)` (the sign flips on the right). The line through them gives:
- **angle** = `atan2(dy, dx)` relative to the body's +x axis; 0 means parallel, plus means the front sensor is farther from the wall;
- **distance** = the perpendicular distance from the body centre to that line.

Because the distance is perpendicular, it is **smaller than a single beam reading** when the wall is tilted (`D cos(angle)`).

**Accuracy.** The angle error is about `atan(reading error / baseline)`. With +-3 mm and a 10 cm baseline that is about +-1.7 degrees; with 20 cm it is about +-0.9 degrees. Wider spacing, better angle.

The older demo 3 used two sensors on a desk (an ESP32, two VL53L0X) and the same `Terrain.wall` code, just with the two sensors placed at `x = +-baseline/2`. Nothing is rewritten for the demo.

**Current bench (Arduino Mega + ESP32-CAM + 1 ToF + 1 MPU6050).** One ToF cannot give a wall angle, so the wall demo is gone from this bench. The single sensor takes slot 1 (`front_low`, the low forward beam) of the real `geometry.yaml`; `demo/mega_bench.py` feeds it, and the MPU6050, to M3's own `PerceptionPipeline`. What M3 can say with one beam: something closer than L (0.203 m) is `go_around` with a distance. It cannot say `clear` (that needs both flat beams and the angled beam to agree), so the script prints `clear to 0.20 m`, which is a weaker claim on purpose. The Mega only reads the sensors and prints lines (an 8-bit AVR cannot run `orientation.h`, which needs the C++ standard library); tilt and upside-down are computed on the laptop by `orientation.py`, the Python twin of the same algorithm. The ESP32-CAM is a Wi-Fi snapshot camera (`/capture`, 320 x 240) read by the laptop; it is not wired to the Mega.

## A6. The goal marker (P4)
An **ArUco marker** is a black-and-white square with an ID that is easy to find in a picture. We use the 4x4 dictionary, ID 7, 8 cm side.
1. OpenCV finds the marker corners in the image and reads the ID. Other IDs are ignored.
2. `solvePnP` (Perspective-n-Point, mode `IPPE_SQUARE`) takes the 4 corners in the image, the real marker size and the camera intrinsics, and returns where the marker is **in the camera frame**.
3. A fixed rotation (`optical_to_body_rotation`) and the camera's position on the body (`camera_origin_body_m`) convert that to the **body frame**.
4. Output: `position_body_m` (x forward, y left, z up), `bearing_rad = atan2(y, x)`, `range_m = hypot(x, y)`.

Hand check (demo 4): the test picture draws the marker 80 pixels wide; with focal length 300 px and side 0.08 m, the depth is `300 * 0.08 / 80 = 0.30 m`. The example camera sits 0.10 m ahead of the body centre, so the answer is about 0.40 m. The program prints 0.404 m. Right.

The camera frame size must match the calibration (320 x 240), or the program refuses (`--allow-resize` rescales it).

## A7. The perception message
Everything leaves M3 as one JSON message on the `perception` topic (manual 10.3):
```
{"topic": "perception", "data": {
   "ahead":       {"kind": "climb_candidate", "distance_m": 0.12, "height_m": 0.0249, "ledge": false},
   "walls":       {"left": {"distance_m": 0.33, "angle_rad": 0.0}, "right": {...} | null},
   "orientation": {"roll_rad": 0.0, "pitch_rad": 0.0, "upside_down": false},
   "marker":      {"id": 7, "position_body_m": [x, y, z], "bearing_rad": ..., "range_m": ...} | null }}
```
The set of `ahead.kind` values is part of the shared contract and is checked in `../integration/tests/test_contract.py`.

M3's input adapters (`adapters.py`) accept three formats and normalize them: M3's own JSON (metres), the robot's telemetry from `protocol.h` (`tof_mm` with `0xFFFF` = invalid, `roll`, `pitch`, `upside_down` as 0/1), and MuJoCo CSV logs.

## A8. How M3 connects to the rest
```
robot (M2 / physics) --UDP telemetry--> M5 bridge --WebSocket "telemetry"--> m3_bridge.py --"perception"--> bridge --> dashboard, M4 behavior
```
`demo/m3_bridge.py` reads the telemetry (7 ToF distances, roll, pitch, flag, foot positions) and publishes `perception`. Two things it fixes on the way:
1. PR #2's own loop expected M3's old field names (`tof_m`, `roll_rad`) and marked every real packet `unknown`. The adapter layer already knows the real names, so `m3_bridge.py` uses it.
2. **Standing height.** M3 computes sensor heights for the nominal stance (femur axis 45 mm above the floor). M5's default stance is the zero pose (53.8 mm). At the wrong height a flat floor looks like a ledge. `m3_bridge.py` reads the real body height from the telemetry foot positions and adjusts the sensor heights in every packet. A test shows the false ledge appears without this fix.

If telemetry stops for 1 s, perception becomes `unknown` (a deliberate M3 decision: no data, no guess).

---------------------------------------------------------------------------------------------------

# PART B: THE CODE, FILE BY FILE

| File | What it does | Read it for |
|---|---|---|
| `firmware/src/estimation/orientation.h` | roll, pitch, upside-down on the ESP32 (header only, about 90 lines) | A3 |
| `laptop/perception/orientation.py` | the same in Python | A3 |
| `laptop/perception/terrain.py` | ToF filter, ahead classes, walls (about 130 lines) | A4, A5 |
| `laptop/perception/vision.py` | ArUco detect + `solvePnP` + frame change | A6 |
| `laptop/perception/adapters.py` | three input formats to one | A7 |
| `laptop/perception/pipeline.py` | `PerceptionPipeline`: ToF + attitude + marker in, one packet out | A7 |
| `laptop/perception/config.py` | loads M1's geometry yaml and `config/perception.yaml` | where the numbers come from |
| `laptop/perception/__main__.py` | command line (`--once`, `--stdin`, `--replay`, `--vision-only`, `--bridge`) | running it |
| `config/perception.yaml` | tolerance, level limit, marker ID, side, camera calibration | tuning |
| `tools/perception/generate_test_inputs.py` | makes the synthetic marker PNGs and sample logs | demo 4 |
| `tools/perception/orientation_cli.cpp` | feeds an IMU CSV to `orientation.h` | demo 1 without hardware |
| `demo/mega/mega_sensors/` | **current bench.** Mega sketch: MPU6050 + one VL53L0X, prints SI-unit lines; `mpu6050_si.h` (counts to SI, bias) | bench demo |
| `demo/esp32/cam_snapshot/` | **current bench.** ESP32-CAM sketch: Wi-Fi snapshot server `/capture` (QVGA) | bench demo, marker |
| `demo/mega_bench.py` | **current bench.** reads the Mega lines (and camera pictures), runs M3, prints tilt, what is ahead and the marker | bench demo |
| `demo/esp32/imu_tilt/` | older: ESP32 demo 1 sketch (runs `orientation.h` on the ESP32) | older demo 1 |
| `demo/esp32/two_tof_wall/` | older: demo 3 sketch, two VL53L0X, XSHUT address trick | older demo 3 |
| `demo/two_tof_wall.py` | older: reads the serial lines, prints wall distance and angle | older demo 3 |
| `demo/m3_bridge.py` | M3 on M5's bridge, with the stance compensation | A8 |
| `demo/tests/` | 149 tests (no hardware; a stand-in bridge replaces M5's) | the proof |
| `laptop/tests/perception/` | M3's own 14 tests (1 skipped) | the proof |
| `firmware/test/estimation/orientation_test.cpp` | C++ test, prints `Orientation: PASS` | the proof |

## What the tests prove (and how)
- **Sketches compile**: both `.ino` files compile with `-Werror` against small Arduino stand-in headers (`demo/tests/arduino_stubs/`). This does not replace trying them on a board.
- **Raw counts to tilt**: raw MPU6050 numbers (with gyro zero drift) go through the same C++ filter; upright, 30 degrees, upside down, and back give the expected angles; the flag opens at 110-135 and closes at 80-112 degrees (hysteresis).
- **Wall math**: 3 baselines x 3 distances x 7 angles (63 cases) equal the analytic answer within 0.01 degree and 0.1 mm. Invalid or out-of-range gives `None`, not a wrong number. The error budget in the docstring is checked.
- **Bridge** (against a small stand-in bridge here, and against M5's real bridge and M4's robot in `../integration`): M3 reads telemetry in `protocol.h` format and finds both walls; a flat floor is `clear` at two stances; **without** the stance fix the floor wrongly shows as a ledge (a control test); when telemetry stops, perception goes `unknown`.
- **Contract**: slot positions and `ahead.kind` values agree with M1 and the rest (`../integration/tests/test_contract.py`).

---------------------------------------------------------------------------------------------------

# PART C: RESULTS AND HONEST LIMITS

## Results (measured here)
| Item | Result |
|---|---|
| M3 tests | 14 (PR #2, parity test included) + 149 (this folder, plus the C++ test) pass: `./run_tests.sh` |
| C++ orientation test | `Orientation: PASS` |
| Replay of `telemetry.example.jsonl` | `clear`, `climb_candidate` (0.12 m, 24.9 mm), `unknown` (upside down), `crawl_candidate`, `go_around` |
| Marker demo | ID 7 found at 0.404 m, bearing 0.07 degrees (hand check 0.40 m) |
| Wall demo (sim) | distance 0.30 m, angle follows the swing (0 to about 10 degrees) |
| In the full app (MuJoCo robot) | 25 `perception` packets per second, `ahead: clear`, left wall 0.898 m (true 0.90), right wall 0.297 m (true 0.30) |

## What does NOT meet the promises, or is not proven
1. **No hardware was tried.** The sketches compile (the camera sketch does not even compile here: no ESP32 board package) and the chain is checked on the computer, but nothing ran on a real Mega, ESP32-CAM, MPU6050 or VL53L0X. Accuracy numbers are from the formulas (and a 63-case check against them), not from a ruler.
2. **M1's sensor placement is a placeholder (see `FIXES.md`).** The `front_low` sensor sits 44.6 mm above the floor, but 30% of H is 35 mm. A step of exactly 30% H can pass under that beam. M3 prints a warning for this (use `--strict-front-low` to make it an error). M3 now reports such steps as `go_around` through the angled beam, but cannot call them climbable (top and face look the same to one beam): M1 must lower the sensor to 25 mm or less.
3. **One ray, one cone.** A step is only "a candidate": width and depth are unknown. A thin obstacle between two beams may be missed.
4. **The ledge detector is weak.** An out-of-range down ray alone does not prove a drop (a dark or shiny floor looks the same). It is a target of manual 3.2, marked as a candidate.
5. **Stance dependence.** Step height uses sensor heights measured for a stance. The bridge corrects this from the foot positions; on the real robot M1/M4 should provide the floor reference. H itself has two definitions in the project (zero pose 85.4 mm vs. M4 stance 76.6 mm): the team must pick one.
6. **The camera is not calibrated.** The intrinsics (focal 300 px) are assumed. Marker accuracy at a real distance is untested; the only test image is synthetic.
7. **ToF surfaces.** Time-of-flight sensors struggle with glass, black matt and very shiny surfaces and in bright sunlight. The manual limits the arena to matt, light surfaces.
8. **Filter delay.** The 3-sample median makes a sudden change appear 2 samples late.
9. **Vibration.** The attitude filter was tested on clean data. Real walking adds vibration; the 7.8 to 11.8 m/s^2 gate helps, but the time constant (0.35 s) is not tuned on a moving robot.

## Limits of the simulation (say these before the professor does)
- The MuJoCo ToF beams are thin rays, the real sensor has a 25 degree cone.
- The simulated IMU is perfect (no noise, no bias).
- The perception message is not yet used by M4's behavior; the maze demo uses its own idealised three distances.

---------------------------------------------------------------------------------------------------

# PART D: POSSIBLE QUESTIONS FROM A PROFESSOR (with answers)

**Q1. What exactly is your module, and what does your demo prove?**
M3 turns raw ToF, IMU and camera data into facts: what is ahead, where the walls are, how the body is tilted, where the goal marker is. The demo proves, without a robot, that each of the four promises works on its own: tilt and upside-down, obstacle classes, wall distance and angle, marker position. It also shows that the same code runs inside the full application, connected to M5's bridge.

**Q2. Why a complementary filter and not just the accelerometer, or just the gyro?**
The accelerometer is correct on average but noisy and fooled by acceleration (walking shakes it). The gyro is smooth but integrates a small error into a slow drift. The complementary filter takes the fast part from the gyro and the slow part from gravity. It is a few lines of arithmetic, which suits an ESP32 and needs no matrix library. A Kalman filter would do the same job with more tuning.

**Q3. Why track the "up" vector and not roll and pitch directly?**
Roll and pitch as angles have singularities and wrap around (at 90 degrees pitch the roll is undefined). The up vector is always well defined, and roll, pitch and the upside-down test all come from it. That is why the upside-down flag works at any angle.

**Q4. What is the hysteresis for?**
At the boundary the signal wobbles. With one threshold the flag would flip on and off. With two (120 degrees to turn on, 100 to turn off) it changes once and stays. M4's self-righting and M2's safety logic need a stable flag.

**Q5. Why do you ignore the accelerometer when its length is not about 1 g?**
At rest the accelerometer length equals gravity (9.81 m/s^2). If it reads much more or less, the robot is accelerating or hitting something, and the direction is not gravity. Using it would tilt the estimate. I accept 7.8 to 11.8 m/s^2.

**Q6. How does the robot decide that a step is climbable?**
The low beam sees a near surface. The 30-degree down ray hits the step; from its reading I compute the height `z - d sin(a)` (with the body pitch added to the angle). If the high beam sees nothing within 1 L and the height is at most the climb limit (26 mm, what M4's robot really climbs; the project promise is 30% of H), the class is `climb_candidate`. Everything else near is `go_around`.

**Q7. Why only "candidate" and not "climbable"?**
One ray cannot measure width or depth. A narrow post and a wide step look the same. The decision belongs to M4's behavior or the operator, who can look from several positions.

**Q8. Why the median of three readings?**
ToF sensors give an occasional wrong value. The median removes one outlier and costs only two samples of delay. A mean would smear the outlier into the result.

**Q9. How do two distance readings give an angle and a distance?**
Each reading gives one point on the wall (sensor position plus the reading along the side axis). Two points make a line. The line's slope is the angle; the perpendicular distance from the body centre to the line is the distance. The perpendicular distance is smaller than a single reading when the wall is tilted.

**Q10. How accurate is the wall angle?**
About `atan(sensor error / spacing)`. With the VL53L0X (+-3 mm) and 10 cm spacing, about +-1.7 degrees; 20 cm gives about +-0.9. I checked the formula at 63 geometries on the computer. I have not measured it on hardware.

**Q11. How does the marker position come from a picture?**
OpenCV finds the four corners of the ArUco square. Because the real side length (8 cm) and the camera calibration are known, `solvePnP` computes the marker's 3D pose in the camera frame. A fixed rotation and the camera's position on the body give the position in the body frame, from which I compute bearing and range.

**Q12. What happens if the camera or a sensor fails?**
Missing or invalid data becomes `unknown` or `null`; M3 never guesses. If telemetry stops for a second, the whole perception goes `unknown`. Upside down also gives `unknown` for ahead and walls, since the beams point the wrong way.

**Q13. How do you know M3 agrees with the other modules?**
The shared contract (`protocol.h`, `conventions.md`) is checked in code: `../integration/tests/test_contract.py` checks that M3's sensor slots sit where M1's yaml says, that the `ahead.kind` values are the agreed set, and that the perception message has the fields M4 and M5 read. The C++ orientation code and its Python copy are tested against each other.

**Q14. What did you find that is wrong in the design?**
M1's `front_low` sensor is at 44.6 mm and 30% of H is 35 mm, so a 30% step can pass under the beam. Also the project defines H two ways (zero pose and M4's stance). M3 compensates in the bridge, but the team must agree. And PR #2's bridge loop read the wrong field names; `m3_bridge.py` fixes that.

**Q15. Is this real hardware?**
No. Everything runs on the computer or in simulation; the ESP32 sketches compile but were not run on a board. The README says which parts were checked and how.

---------------------------------------------------------------------------------------------------

# PART E: HOW TO LEARN IT (about 4 hours)
1. Run the four demos with `DEMO_GUIDE.md` (30 min). Watch first, then read.
2. Read `orientation.h` (45 min). Tilt a phone or the IMU in your hand and predict roll, pitch and the flag before you look.
3. Read `terrain.py` `update` (45 min). Draw the robot from the side with the three beams and one step on paper: which class do you get at 10 cm, 20 cm, 30 cm?
4. Read `Terrain.wall` (20 min). Do one example by hand with baseline 0.10 m and readings 304 and 296 mm (angle `atan(8/100)`, about 4.6 degrees).
5. Read `vision.py` and redo the 0.40 m marker calculation (30 min).
6. Read `m3_bridge.py` and the three bridge tests (30 min). Explain why a flat floor looks like a ledge at the wrong height.
7. Break something on purpose and read the failure: change the median to a mean, flip the wall sign, remove the 1 g gate (30 min).
8. Practice Part D out loud, in your own words (45 min).

# PART F: GLOSSARY
- **ToF**: time-of-flight distance sensor (VL53L0X). **FOV**: field of view (25 degrees cone). **Slot**: fixed position number of a ToF sensor (0 to 6).
- **IMU**: inertial measurement unit (MPU6050): accelerometer + gyroscope. **Roll / pitch**: tilt sideways / forward-backward. **Yaw**: heading (not measured by M3).
- **Complementary filter**: fast signal from one sensor, slow signal from another. **Bias**: constant error of a gyro at rest. **Hysteresis**: two thresholds so a flag does not flicker.
- **Median**: the middle value of a list. **Out of range**: the sensor sees nothing within its maximum distance. **Invalid**: no reading.
- **H / L**: standing height / body length. **Candidate**: a guess that needs a second opinion.
- **ArUco**: a square marker with an ID. **PnP (Perspective-n-Point)**: finding an object's 3D pose from the picture positions of known points. **Intrinsics**: the camera's focal length and centre in pixels.
- **Body frame**: x forward, y left, z up, origin at the body centre. **Telemetry**: the robot's report to the laptop. **Topic**: a named message channel on the WebSocket (`perception`).
- **Stub**: a small fake file that stands in for a real library in a test (the Arduino headers).
