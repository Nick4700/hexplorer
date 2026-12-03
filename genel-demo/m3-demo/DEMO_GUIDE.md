# Demo guide: showing M3 (about 10 minutes)

Everything is simulation or bench electronics. No robot. Open a terminal in `genel-demo/m3-demo/` (this folder runs on its own) and use the demo's Python:
```
PY=~/venvs/genel-demo/bin/python
```
Do the setup once, before the audience arrives.

## Setup (once)
```
PY=$PY ./run_tests.sh                                       # M3's own 14 tests OK, Orientation: PASS, 118 passed
mkdir -p demo/samples && $PY tools/perception/generate_test_inputs.py --out-dir demo/samples
g++ -std=c++17 -Wall -Wextra -Werror -pedantic tools/perception/orientation_cli.cpp -o demo/samples/orientation_cli
```
If you have the boards: load `demo/esp32/imu_tilt/imu_tilt.ino` and `demo/esp32/two_tof_wall/two_tof_wall.ino` (wiring in `README.md`) and keep the Serial Plotter ready. **The hardware path was never run on a real board**; the computer-only path below is the safe default.

## The story in one sentence
"M3 turns raw distance, motion and camera numbers into four facts: what is ahead, where the walls are, how the body is tilted, and where the goal marker is."

## Demo 1: tilt and upside-down (2 min)
Computer only, the same C++ code that runs on the ESP32:
```
demo/samples/orientation_cli laptop/tests/perception/imu.example.csv
```
Say: each line is one IMU sample; the file rolls the robot slowly from upright to upside down. Point at `roll_rad` growing, then `upside_down` turning `true` around 2.2 rad (about 126 degrees).
With the board: open the Serial Plotter (115200), keep the board still for 2 seconds, then tilt it. Lines: `roll_deg`, `pitch_deg`, `flipped` (100 = upside down). Turn it over: `flipped` rises at about 120 degrees and only falls again at about 100 degrees (hysteresis).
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

## Demo 3: wall distance and angle from two sensors (2 min)
No board: `$PY demo/two_tof_wall.py --source sim --baseline 0.10`
With the board: `$PY demo/two_tof_wall.py --port /dev/ttyUSB0 --baseline 0.10`
Say: two sensors 10 cm apart look at one wall. Each gives a point; two points give a line: its tilt is `angle`, the straight-line distance from the middle is `dist`.
Expect in the simulation: `dist` stays near 0.30 m and `angle` swings from 0 to about +10 degrees.
With the board: hold a book as the wall, rotate it, compare with a protractor. Accuracy: about +-1.7 degrees at 10 cm spacing. If you cover a sensor, the line shows `---` (no result is better than a wrong one).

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
