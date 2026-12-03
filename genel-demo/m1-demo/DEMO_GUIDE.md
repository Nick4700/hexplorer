# Demo guide: showing M1 (about 5 minutes)

The M1 demo: the real hexapod stands still in the **zero pose**, driven by an ESP32. Before the audience arrives, do the
safety steps. If anything is missing, show the "no hardware" part, which proves the same logic.

## Setup (once, with the robot)
1. Robot on a stand, legs free, **servo power OFF**. Check the wiring in `README.md` (SDA 21, SCL 22, OE 27 with pull-up, grounds joined).
2. `python tools/gen_zero_pose.py` (only if `calibration.yaml` changed), open `demo/esp32/zero_pose/zero_pose.ino`
   in the Arduino IDE (board ESP32 Dev Module), upload, open the Serial Monitor at 115200.
3. The monitor prints `boards: 0x40 found, 0x41 found` and the 18 pulses. If a board says NOT FOUND, stop and fix the I2C wiring.

## The story in one sentence
"M1's geometry says what the zero pose is, the calibration file says which pulse each servo needs for it, and the ESP32 holds it."

## Demo (2 min)
1. Say what the zero pose is: coxa straight out, femur horizontal, tibia straight down (`interfaces/conventions.md`). Show `zero_pose_table.h`: 18 rows, board and channel from M2's calibration file, 1500 us each while the calibration is the placeholder.
2. Switch the servo power ON. The countdown (5 s, LED blinking, servos off) ends and all 18 servos move to the zero pose together. The robot stands still.
3. Type `o` + Enter: every servo goes limp. Type `z`: it holds the pose again.
4. Calibration idea (30 s): `s 3 1600` moves one servo; the monitor prints the offset to write into `calibration.yaml`. "On the jig we do this once per servo, regenerate the table, and the pose becomes exact."

## No hardware (3 min, always works)
```
PY=~/venvs/genel-demo/bin/python ./run_tests.sh
```
Say: the generator refuses a zero pose outside the joint limits or a pulse outside a servo's limits (tests show both). The real sketch is compiled with `-Werror` and run on the computer against a fake Arduino core that logs every pin and I2C write: first OE high (servos off), both boards set to 50 Hz, 18 channel writes of 307 ticks (1500 us) while still off, then OE low. `o` turns all 18 channels off.

## Questions you may get
- **Why a 5 s countdown?** The servos jump to the pose at once; people step back, servo power can be switched on only when ready. Outputs are off until then (OE pull-up).
- **Why generate the table?** One source of truth: `calibration.yaml` (M2) and `geometry.yaml` (M1). Nothing typed into the sketch.
- **Is the pose exact?** Not yet: the offsets are placeholders. After the jig calibration it is exact to the servo resolution.
- **Was it tried on the real robot?** No. See "Honest limits" in `README.md`.
