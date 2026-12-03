# M3 fixes after the tester's report

Changes to Ahmet's code (PR #2) in `laptop/perception/` and `config/perception.yaml`, with the tests that prove them
(`demo/tests/test_m3_fixes.py`, 41 tests; Ahmet's own 14 tests are unchanged and still pass, and the C++/Python parity test now runs).
Run everything: `PY=~/venvs/genel-demo/bin/python ./run_tests.sh`.

## Bugs

| # | Problem | Fix | File |
|---|---|---|---|
| 1 | Bridge mode answered `unknown` to every real robot packet | `bridge_loop` converts the packet with `normalize_telemetry` (protocol.h names `tof_mm`, `roll`, `pitch`, 0/1) before `perception()` | `__main__.py` |
| 2 | A 50-80 mm step read `climb_candidate` (height 13-36 mm) at 25-20 cm | the angled ray must land behind the riser: `hit_x >= riser_x + tolerance` (was `-`). A hit on the riser face is not a step height | `terrain.py` |
| 3 | 20-40 mm steps read `clear` (front_low is 44.6 mm up, the flat beams pass over) | the angled beam now reports them: `go_around` (never `clear`). **Not** `climb_candidate`, see "Finding" | `terrain.py` |
| 4 | A far or tiny marker was reported 0.5 m wrong (2.5 m) | corner refinement `CORNER_REFINE_SUBPIX`; markers under 15 px or beyond 1.8 m are rejected (`min_marker_px`, `max_range_m`) | `vision.py` |
| 5 | M3 said climbable up to 35 mm (0.3 x its H), the robot climbs 26 mm | new config `climb_limit_m` (default 0.3 x H, so nothing changes without it); `config/perception.yaml` sets 0.026 (M4: climbs 20, 23, 26 mm; 30 mm blocks) | `terrain.py`, `config/perception.yaml` |

## Weak points

| Item | What was done |
|---|---|
| Filter after a reset | `warmup_samples` (config 3): a slot has no distance until 3 readings are in. "Out of range" needs no history. `--once` and `--stateless` use 1 |
| Wall angle noise | `wall_smoothing` (config 0.5): weight of the previous result. with 5 mm sensor noise the spread of the angle drops by at least a fifth (tested); a steady wall is unchanged |
| `m3_bridge.py` changed H | it now moves only the sensor heights with the stance; H and the climb limit stay fixed |
| C++/Python parity test skipped silently | `run_tests.sh` builds `build/orientation_cli.exe`, the name the test looks for |
| Gyro drift, heavy vibration | already handled on the robot side: M2 `hal_esp32.cpp` averages the gyro bias at boot and sets the MPU6050's 44 Hz low-pass; the M3 sketch does the same. The rigid mounting is M1's |

## Finding: why a low step is `go_around`, not `climb_candidate`
One angled beam cannot tell the TOP of a low step from the FACE of a taller one: a 40 mm step's face at 24 mm height reads
exactly like a 24 mm step's top. While the robot approaches, the face height only creeps up (about 3 mm per reading, less
than the 6 mm tolerance), so "three steady readings" still passed and a 30-40 mm step briefly read `climb_candidate`: the
bug of #2 again. Without knowing how far the robot has moved this cannot be made safe, so an object seen only by the angled
beam is `go_around`. Consequence with M1's current sensor height: no step is both visible to the flat beams (taller than
44.6 mm) and climbable (26 mm). **The fix is M1's: front_low at or below about 25 mm.** Then the normal rule works (tested:
with front_low at 15 mm a 20 and a 23 mm step become `climb_candidate`, 30 mm and taller stay `go_around`).

## For the team
- **M1:** lower `front_low` to 25 mm or less (`geometry.yaml` sensors, slot 1). We never edit your file.
- **M4:** the climb command may rely on `climb_candidate` only; `go_around` means "do not climb on M3's word".
- **All:** agree one definition of H (zero pose 85.4 mm, M4 stance 76.6 mm, M3 with brackets 116.6 mm). Until then
  `climb_limit_m` carries M4's measured capacity.
- Not covered by a real sensor: the VL53L0X has a 25 degree cone, the simulator uses thin rays. The cone makes the low beam
  see a low step from farther away than the simulator shows. This was not tested: it needs a real sensor.
