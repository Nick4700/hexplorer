# Demo guide: showing M3 (about 10 minutes)

Everything is simulation or bench electronics. No robot. Open a terminal in `genel-demo/m3-demo/` (this folder runs on its own) and use the demo's Python:
```
PY=~/venvs/genel-demo/bin/python
```
Do the setup once, before the audience arrives.

## Setup (once)
```
PY=$PY ./run_tests.sh                                       # M3's own 14 tests OK, Orientation: PASS, 149 passed
mkdir -p demo/samples && $PY tools/perception/generate_test_inputs.py --out-dir demo/samples
g++ -std=c++17 -Wall -Wextra -Werror -pedantic tools/perception/orientation_cli.cpp -o demo/samples/orientation_cli
```
If you have the boards (Arduino Mega + MPU6050 + one VL53L0X + ESP32-CAM): load `demo/mega/mega_sensors/mega_sensors.ino` on the Mega and `demo/esp32/cam_snapshot/cam_snapshot.ino` on the camera (wiring in `README.md`), then run `$PY demo/mega_bench.py --port <Mega port> --cam http://<camera ip>/capture`. **The hardware path was never run on a real board**; the computer-only path below is the safe default.

## The story in one sentence
"M3 turns raw distance, motion and camera numbers into four facts: what is ahead, where the walls are, how the body is tilted, and where the goal marker is."

## Demo 1: tilt and upside-down (2 min)
Computer only, the same C++ code that runs on the ESP32:
```
demo/samples/orientation_cli laptop/tests/perception/imu.example.csv
```
Say: each line is one IMU sample; the file rolls the robot slowly from upright to upside down. Point at `roll_rad` growing, then `upside_down` turning `true` around 2.2 rad (about 126 degrees).
With the Mega: `$PY demo/mega_bench.py --port /dev/ttyACM0` (no board: `--source sim`). Keep the board still for 2 seconds after reset, then tilt it. The line shows `roll`, `pitch` and `upright` / `UPSIDE-DOWN`. Turn it over: the flag turns on at about 120 degrees and only off again at about 100 degrees (hysteresis). The Mega only sends sensor numbers; the tilt is computed on the laptop by M3's `orientation.py`.
Expect `Orientation: PASS` from the C++ test: `g++ -std=c++17 firmware/test/estimation/orientation_test.cpp -o demo/samples/ot && demo/samples/ot`.

## Demo 2: what is ahead, from seven distances (2 min)
Run:
```
$PY -W ignore -m laptop.perception --geometry laptop/tests/perception/geometry.example.yaml \
    --replay laptop/tests/perception/telemetry.example.jsonl
```
Say: each line is one perception message. The five lines are five situations, in this order: `clear`, `climb_candidate`, `unknown` (the robot is upside down), `crawl_candidate`, `go_around`.
Point at the second line: distance 0.12 m, height 24.9 mm. Say: "the 30-degree down-looking sensor measured the step; M3 says it is climbable because it is below 30% of the body height."
Say: "candidate" means "looks possible"; one ray cannot see the width, so M4 or the operator decides.
Note: this file uses M3's example geometry (H = 250 mm), not the real robot's.

## Demo 3: what is ahead, from one distance sensor (2 min)
No board: `$PY demo/mega_bench.py --source sim`
With the board: `$PY demo/mega_bench.py --port /dev/ttyACM0` (Mega with one VL53L0X looking forward).
Say: the real robot has seven distance sensors; on this bench there is one, standing in for the low forward beam (slot 1). M3 reads its position from the same `geometry.yaml` as the robot.
Expect in the simulation: while the "wall" is farther than 0.20 m the line says `clear to 0.20 m`; when it comes closer, `obstacle (go_around)` and its distance.
With the board: hold a book in front of the sensor and move it. Check against a ruler (about +-3 mm).
Say honestly: one beam can say "something is close". It cannot say "the way is free" (a ledge or a low step looks the same), so the script does not use M3's word `clear`. It also cannot give a wall angle: that needs two side sensors, which the full robot has and this bench does not.
Camera (optional): add `--cam http://<camera ip>/capture` and hold up the ArUco marker (ID 7, 8 cm): the line gets `marker 7: bearing .. deg, range .. m`. Without a camera: `--image demo/samples/marker_id7.png`. The camera numbers are rough until the camera is calibrated.

## Demo 4: the goal marker (1.5 min)
Run:
```
$PY -W ignore -m laptop.perception --geometry laptop/tests/perception/geometry.example.yaml \
    --vision-only --image demo/samples/marker_id7.png
```
Say: the picture is a synthetic image of the ArUco marker, 80 pixels wide. The program finds it, reads ID 7 and prints `position_body_m`: about 0.40 m ahead, 0 sideways.
Hand check you can say aloud: depth = focal length x size / pixels = 300 x 0.08 / 80 = 0.30 m, plus the camera sitting 0.10 m ahead of the body centre = 0.40 m.
Then run it on `marker_id8.png`: the output says `"marker": null`. Say: "the wrong ID is ignored."

## Demo 5: everything inside the full app (2 min)
Run (needs a window; or add `--browser`):
```
(cd ../integration && $PY genel_demo.py --robot mujoco --m3)    # needs m4-demo and m5-demo next to this folder
```
Say: this is the physics robot behind the real protocol. M3 reads its telemetry and publishes `perception` 25 times a second. In the terminal you will see the perception rate; the arena has walls at 0.30 m (right) and 0.90 m (left). M3 reports 0.297 m and 0.898 m, and `ahead: clear`.
Backup: the numbers above are in `STUDY.md` Part C.

## Questions you may get
- **Why a filter on the IMU?** The accelerometer is noisy and gets fooled while walking; the gyro drifts. The filter takes the fast part from the gyro and the slow part from gravity.
- **Why does the upside-down flag have two thresholds?** To stop it flickering (hysteresis): on at about 120 degrees, off at about 100.
- **Is it real hardware?** No. The sketches compile and the chain is tested on the computer, but nothing ran on a real board. `STUDY.md` Part C lists this.
- **Does the robot see steps it can climb (26 mm)?** Not with M1's current sensor: front_low is 44.6 mm up, so the flat beams pass over low steps. The angled beam still reports them as `go_around` (never `clear`, never climbable); lowering front_low to 25 mm or less (M1) fixes it. Details and tests: `FIXES.md`.
- **What if the geometry changes again?** Replace the yaml; M3 reads positions and heights from it.
- **Why did you need `demo/m3_bridge.py`?** PR #2's own loop expected old field names and called every real packet `unknown`; and the sensor heights depend on the standing height (the two stance definitions in the project).
