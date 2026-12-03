# M1 demo: geometry package and the zero-pose stand

M1 (mechanical and power) delivers the robot's geometry: `geometry/geometry.yaml` (v1) and everything generated from it.
This folder runs on its own; it needs no other module.

| Path | What |
|---|---|
| `geometry/` | M1's published geometry package, **read-only copy** (see `geometry/README.md`): `geometry.yaml`, MuJoCo and URDF models with the CAD meshes, C++ header, 762 IK test vectors, reference kinematics, generators |
| `interfaces/` | read-only copy of the repo's shared contract (`protocol.h`, `conventions.md`, `calibration.yaml`, ...) |
| `demo/` | the M1 demo: the hexapod stands still in the zero pose, driven by an ESP32 (next step, see below) |
| `run_tests.sh` | the checks below |

## Run
```
PY=~/venvs/genel-demo/bin/python ./run_tests.sh      # validate.py (must end ALL CHECKS PASSED) + generated files are up to date
~/venvs/mujoco/bin/python geometry/python/demo_mujoco.py                  # tripod walk of the reference IK (needs mujoco)
python -m mujoco.viewer --mjcf=geometry/models/hexplorer.xml                 # look at the robot
```

## Zero pose (the M1 demo: the hexapod stands still)
Zero pose = coxa straight out, femur horizontal, tibia straight down, all 18 joint angles 0 (`interfaces/conventions.md`,
section 4). It is also the calibration pose. `demo/esp32/zero_pose/zero_pose.ino` holds it with an ESP32 and the two servo boards.
Script and safety steps: `DEMO_GUIDE.md`.

| File | What |
|---|---|
| `demo/esp32/zero_pose/zero_pose.ino` | the sketch: 5 s countdown with servos off, then 18 pulses, then outputs on. Serial commands `z` `o` `s <i> <us>` `?` |
| `demo/esp32/zero_pose/zero_pose_table.h` | **generated**: board, channel and pulse of every servo, from `interfaces/calibration.yaml` |
| `tools/gen_zero_pose.py` | makes the table; refuses a zero pose outside the joint limits (incl. the coupled femur/tibia table) or a pulse outside a servo's limits |
| `demo/tests/` | compiles the sketch with `-Werror` and RUNS it on the PC against a fake Arduino core that logs every pin and I2C write |

Wiring (same pins as M2's firmware, `m2-demo/firmware/src/esp32/pins.h`): ESP32 GPIO21 SDA and GPIO22 SCL to both PCA9685
boards (0x40 left legs, 0x41 right legs, set with the address jumper); GPIO27 to the OE pin of both boards with a 10 k
pull-up to 3V3 (servos stay off while the ESP32 boots); servo power from the bucks to the boards' V+, all grounds joined.

**Calibration:** `interfaces/calibration.yaml` is still the placeholder (every offset 0, so every servo gets 1500 us). On the
zero-pose jig, use `s <i> <us>` to move one servo until its horn is exactly at zero, copy the printed `offset_rad` into
`calibration.yaml`, run `python tools/gen_zero_pose.py`, upload again. (calibration.yaml is M2's file: change all copies together.)

## Honest limits
- **Never run on a real ESP32, PCA9685 or servo.** What is proven: the table follows the yaml, the sketch compiles with `-Werror`,
  and its behavior on a fake I2C bus is correct (outputs off first, right register writes, right order). Pin numbers come from M2's
  proposal and still need M1's wiring harness to confirm them.
- The pulse-to-angle scale (`us_per_rad` 636.6) is an estimate; with placeholder offsets the robot is only approximately in the zero pose.
- The current drawn when all 18 servos start together is not measured; first power the servos from a current-limited supply.
