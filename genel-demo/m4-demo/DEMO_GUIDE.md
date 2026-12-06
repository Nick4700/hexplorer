# Demo guide: showing M4 (about 10 minutes)

Everything is simulation. No robot. Open a terminal in `genel-demo/m4-demo/gait/` (everything below is run from there; the maze code is in the neighbour folder `../laptop/behavior/`). The whole check in one go: `../run_tests.sh`. Do the setup once, before the audience arrives.

## Setup (once)
```
cmake -S . -B build && cmake --build build      # builds the C library and tests
ctest --test-dir build                          # should say: 100% tests passed
./mj.sh -m unittest discover -s python          # should say: OK
./mj.sh -m unittest discover -s ../laptop/behavior   # maze and wall-following tests: OK
```
Have the saved GIFs ready as a backup (`build/plots/*.gif`). If a live window misbehaves, open the GIF instead.

## The story in one sentence
"M4 turns a wish like 'walk forward with a tripod gait' into 18 joint angles, and a behavior layer decides where to go."

## Demo 1: leg IK/FK with tests (1.5 min)
Run: `./build/test_kinematics`
Say: IK = from a foot position to three joint angles. FK = the reverse. They must agree. The tests check
- your hand numbers (11.6 / -25.4 deg),
- zero pose and joint signs,
- about 19,000 round trips,
- unreachable points are refused,
- all **762 rows of M1's official test file** (`Oracle.M1TestVectors`).
Expect: `17 tests PASSED`. The numbers come from `geometry.yaml`, nothing is hard-coded: when M1 changed the design (v0 to v1) only 3 test constants needed an update.

## Demo 2: foot step cycle plot (1.5 min)
Run: `python3 python/step_cycle_plot.py --leg ML`
Say: the top plot is the foot path (straight on the ground, half-ellipse in the air). The bottom plot is the three joint angles over one cycle, with the limits as lines. The code calls the real C library.
Expect: femur 10 to 41 deg, tibia -46 to -16 deg, 0 unreachable points, 0 limit violations.

## Demo 3: gait animation with 5 live parameters (3 min)
Run: `python3 python/gait_animation.py`
Show, in this order:
1. Tripod: three legs swing while three stand. Point at the gait diagram (bars = foot on the ground).
2. Click **wave**: one leg at a time, rear to front. Slower but more stable.
3. Move the sliders: step height, step length, speed, body height. Say each one in a sentence.
4. Push step height above about 15 mm: a foot turns **red** = a joint limit is violated. That is a real finding about the design.
Backup: `xdg-open build/plots/tripod.gif`.

## Demo 3a: the five parameters, each with a visible effect, changed safely (P6, 2 min)
Run: `./mj.sh python/params_demo.py` (picture: `build/plots/params_effect.png`; add `--physics` to measure the same settings on the MuJoCo robot)
Say: P6 promises five parameters with a visible effect. The table changes each one alone and measures the feet: gait 3 -> 1 legs in the air, step height 12 -> 22 mm lift, step length 20 -> 40 mm stride, speed 0.3 -> 0.6 cycles/s, body height -15 mm lower feet.
Then point at part 2: a bad request (step height 60 mm, step length 200 mm, speed 3, body -50 mm, gait ripple) is cut down and every cut is explained. And part 3: a gait change while walking waits for a stop with all six feet down, then walks again.
Say: "changes happen only at safe moments: new step values at each leg's mid-stance, where the foot position does not depend on them, so no foot jumps. A test throws random requests at it for minutes: no foot moves faster than 0.6 m/s per tick and no pose leaves the joint limits."
With `--physics`: measured speed equals the gait maths for every setting (about 1 minute).

## Demo 3b: the same gait in MuJoCo physics (2 min)
Run: `./mj.sh python/mujoco_walk.py --view`
Say: M1's real CAD model, gravity, friction, servo torque limits. The same gait code drives it.
Tips: the window opens small; zoom with the scroll wheel. Ignore the `libdecor` message.
Numbers to quote: speed 40 mm/s = 0.20 body lengths/s (project target: 0.15), prediction was 40.0, no slip, tilt under 1 deg, femur servo peaks at 54% of stall torque.
Try `--gait wave` (0.12 L/s at default speed: below target; faster speed fixes it).
Backup: `xdg-open build/plots/walk_m1_model.gif`.

## Extras if there is time (each about 1 minute)
- Backward: `./mj.sh python/mujoco_walk.py --view --step-length -0.04`
- Turn in place: `./mj.sh python/mujoco_walk.py --view --step-length 0 --turn 15`
- Climb a step: `./mj.sh python/mujoco_walk.py --view --body-height 0.055 --step-height 0.026 --step-up 23 --seconds 25` (0.3 H = 23 mm, the project promise; a 30 mm step blocks it)
- Maze with legs: `./mj.sh ../laptop/behavior/maze_walk.py` (prints the position error per cell; stays inside the corridor tolerance)
- Self-righting was cancelled (servo cost). If asked about the cover: it raises H and makes the crouch and gap ratios harder (GEOMETRY_REVIEW.md section 7).

## Demo 4: maze wall-following (2 min)
Run: `python3 ../laptop/behavior/maze_demo.py --seed 3`
Say: the robot only knows three distances (front, left, right), like the ToF sensors. Rule: keep the left hand on the wall. In a maze without loops that always finds the goal. Buttons: pause, restart, new maze.
Expect: the robot reaches the goal; the tests check 125 mazes, and that it never goes through a wall.

## Questions you may get
- **Why is the step only 15 mm (the config used to say 30 mm; now it also says max 15 mm)?** From the standing pose the legs reach their joint limits at about 15 mm. It is a design finding; the question is with M1 (see GEOMETRY_REVIEW.md).
- **Can it crouch?** Not yet below 45 mm femur height with 40 mm steps; shorter steps are needed.
- **Is the maze connected to the legs?** Not yet. The maze moves one cell per step. Connecting them is on the to-do list.
- **What if the geometry changes again?** Replace `geometry.yaml`, rebuild, run the tests. Everything is generated from it.
- **Is it real hardware?** No. Simulation only, as the plan says for this demo.
