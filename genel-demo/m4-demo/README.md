# M4 demo: gait, kinematics, behavior (Ali)

> **Layout (genel-demo).** This folder mirrors the main repo and runs on its own: `gait/` is the C library and the Python
> gait code with the physics tests (the old root of this folder: run the commands below from `gait/`), `laptop/behavior/`
> is the maze and wall-following code, `config/` is a copy of the repo config. Whole check: `./run_tests.sh`.
> Maze files moved: `python/maze*.py`, `wall_follow.py`, `test_maze.py` are now `../laptop/behavior/...` (seen from `gait/`).

A small simulated demo of the M4 module of Hexplorer. There is no robot. Everything runs on the laptop.

## The four demos
1. Leg IK/FK with tests  (DONE)
2. Foot step-cycle plot  (DONE)
3. Tripod and wave gait animation with 5 live parameters  (DONE)
4. Maze wall-following in a 2D grid  (DONE)

See STATUS.md for what works today.

## Folders
| Path | What it is |
|---|---|
| `geometry.yaml` | Robot sizes from M1. Never edit by hand. |
| `tools/gen_geometry.py` | Reads the yaml and writes a C header with the numbers. |
| `include/hexplorer/kinematics.h`, `src/kinematics.c` | The leg math in C17. |
| `test/test_kinematics.cpp` | GoogleTest tests for the leg math. |
| `python/hexlib.py` | Python wrapper that calls the C library (through `build/libhexplorer_motion.so`). |
| `python/gait_path.py` | Foot path over one gait cycle: straight stance, half-ellipse swing. |
| `python/step_cycle_plot.py` | Demo 2: draws the foot path and the joint angles. |
| `python/gait.py` | Six legs: tripod and wave timing, body speed, foot position in the body frame. No drawing. |
| `python/gait_animation.py` | Demo 3: the animation window with the 5 controls. |
| `python/params.py` | **P6:** the parameter manager: range check, joint-limit guard, changes at safe moments. |
| `python/params_demo.py` | P6 demo: table, picture (`build/plots/params_effect.png`), `--physics` for MuJoCo. |
| `python/test_params.py` | 19 tests for P6. |
| `python/test_gait.py` | Python tests for the gaits. |
| `../laptop/behavior/maze.py` | Loop-free maze (random, from a seed) and simulated distance sensors. No drawing. |
| `../laptop/behavior/wall_follow.py` | The behavior: `decide()` keeps the left hand on the wall; `run()` drives the simulated robot. |
| `../laptop/behavior/maze_demo.py` | Demo 4: the maze animation. |
| `../laptop/behavior/test_maze.py` | Python tests for the maze and the behavior. |
| `mj.sh` | Runs python3 with MuJoCo available (see MuJoCo section). |
| `tools/gen_mujoco.py` | Reads the yaml and writes a MuJoCo model, `build/hexplorer.xml`. |
| `../laptop/behavior/maze_walk.py` | The maze plan walked by the physics robot (dead-reckoning check). |
| `python/mujoco_selfright_try.py` | Experiment: self-righting (cancelled, kept as a record). |
| `python/mujoco_walk.py` | MuJoCo step 3: the gait walks on the physics model (speed, drift, tilt, torque, GIF, viewer). |
| `tools/audit_geometry.py` | Checks geometry.yaml against the project promises (crouch, step height, torque). Read only. |
| `GEOMETRY_REVIEW.md` | Findings about geometry.yaml v1, written for M1. |
| `python/mujoco_stand.py` | MuJoCo step 2: stand test, torque report, reach sweep, viewer. |
| `python/test_mujoco_model.py` | Checks that the MuJoCo model agrees with the C kinematics (skipped without mujoco). |
| `data/ik_test_vectors.csv` | M1's official test oracle (762 IK rows), copied from main. Checked by the `Oracle` test. |
| `DEMO_GUIDE.md`, `STUDY.md`, `STUDY_TR.md` | Presenting guide and study notes (English and Turkish, with professor Q&A). |
| `CMakeLists.txt` | Build recipe. |
| `build/` | Build output. Git ignores it. Safe to delete. |

## Requirements
cmake, a C/C++ compiler, GoogleTest, Python 3 with PyYAML (the matplotlib and numpy packages are for the later plots).

## Build and test
```
cd ~/projects/hexplorer/genel-demo/m4-demo/gait
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```
Or see every test name: `./build/test_kinematics`

## Demo 2: step-cycle plot
```
python3 python/step_cycle_plot.py                       # leg ML, opens a window, saves a PNG
python3 python/step_cycle_plot.py --leg FL              # another leg
python3 python/step_cycle_plot.py --step-height 0.03    # shows red crosses where limits break
python3 python/step_cycle_plot.py --no-show             # save only (no window)
```
The PNG goes to `build/plots/`. Left picture: the foot path seen from the side. Right picture: the three
joint angles over one cycle (blue = foot on ground, orange = foot in the air). Red crosses mean the IK
result is outside the joint limits with the 5 deg margin.

## Demo 3: gait animation
```
python3 python/gait_animation.py                          # live window with controls
python3 python/gait_animation.py --gait wave              # start with the wave gait
python3 python/gait_animation.py --snapshot 1.0 out.png   # one picture at t = 1 s, no window
python3 python/gait_animation.py --gif out.gif            # 4 s GIF, no window
python3 -m unittest discover -s python -v                 # tests for the gaits
```
What you see: top view of the body (the big rectangle) with its six legs. The body stays in the middle and
walks to the right; the grey dots are the ground sliding backward. A foot is blue on the ground, orange in
the air, and red if that pose breaks a joint limit. Right: the gait diagram (which leg is up when) with a
moving line, and the five controls:

| # | Control | Range | Notes |
|---|---|---|---|
| 1 | gait type | tripod / wave | Tripod: 3 legs up at a time (groups A and B from the yaml). Wave: one leg up at a time, rear to front. |
| 2 | step height | 5-30 mm (animation sliders); config range 10-15 mm | Default 15 mm = the upper limit in `config/gait_params.yaml` (decided 2026-12-06). Above about 15 mm it breaks limits at the standing height. |
| 3 | step length | 0-80 mm | Range from config/gait_params.yaml. About 50 mm is the largest that stays in limits. |
| 4 | speed | 0.1-1.0 cycles/s | Range from config. Body speed = step length x speed / fraction of the cycle on the ground. |
| 5 | body height | 30-55 mm | Height of the femur axis above ground, range from the yaml. Below 45 mm the legs run out of range. |

## Demo 4: maze wall-following
```
python3 ../laptop/behavior/maze_demo.py                              # window with buttons
python3 ../laptop/behavior/maze_demo.py --seed 7 --width 12 --height 8
python3 ../laptop/behavior/maze_demo.py --snapshot end out.png       # picture of the finished run, no window
python3 ../laptop/behavior/maze_demo.py --gif out.gif                # whole run as a GIF, no window
```
Green S = start, gold G = destination marker (the ArUco marker in the real project). The red triangle is the
robot, the blue line is where it has been. Three rays show what its sensors read: red = wall close, green =
open. The buttons are pause/play, restart and new maze (next seed); the slider sets the animation speed.

How it works: the robot only knows three distances (front, left, right), like the ToF sensors in the project. At
each cell it asks `decide()`: left is open, go left; otherwise straight; otherwise right; otherwise turn around
(dead end). In a maze without loops this always reaches the goal, and it walks each corridor at most twice.
The tests check this on 125 mazes of different sizes.

Assumptions: a corridor is 0.35 m wide (the legs span about 0.256 m); the maximum sensor range comes from
geometry.yaml (placeholder values there). Time estimates use the simulated tripod speed from demo 3. The robot
turns in place and moves one cell at a time; the demo does not run the leg gait for each step.

## MuJoCo (physics simulation, in progress)
MuJoCo is installed in `~/venvs/mujoco`. That venv has no PyYAML, which our scripts need, so `mj.sh` runs the
system Python with the venv's packages added. Nothing to export, it works in any new terminal:
```
cd ~/projects/hexplorer/genel-demo/m4-demo/gait
./mj.sh tools/gen_mujoco.py geometry.yaml build/hexplorer.xml   # make the model from the yaml
./mj.sh -m unittest discover -s python -v                       # all tests, including the 6 MuJoCo ones
./mj.sh -m mujoco.viewer --mjcf=build/hexplorer.xml             # look at it (all servos aim at zero pose)
```
If your venv is somewhere else: `MUJOCO_VENV=/path/to/venv ./mj.sh ...`.
Step 1 (done): the model is generated from the yaml and its feet land exactly where the C kinematics says.
Step 2 (done): stand test. The robot is placed in the bent standing pose and the physics runs for 3 s:
```
./mj.sh python/mujoco_stand.py                      # stand on six legs, print height, tilt, servo torque
./mj.sh python/mujoco_stand.py --tripod A           # lift FL/MR/RL: three legs carry the weight
./mj.sh python/mujoco_stand.py --tripod A --sweep   # same, for stance reach 15..40 mm
./mj.sh python/mujoco_stand.py --view               # watch it in the MuJoCo window
```
Results with the yaml values (static, no walking): on six legs the robot holds 44.5 mm (target 45), tilt 0.05 deg,
worst servo 13% of the 0.216 N*m stall torque. On three legs (tripod stance) the femur servos are the busiest:
34% at the standing reach of 22.5 mm, 46% at 30 mm, 62% at 40 mm. The "torque" is what the simulated servo
pushes with; servo sag (angle error) is about 2 deg in the three-leg stance.
Checks in the tests: the floor pushes up with exactly the robot's weight (within 2%), and the femur torque matches
a hand calculation (weight/6 x reach) within 15%.
Step 3 (done): the gait from gait.py walks on the physics model. Joint angles go to the servos at 50 Hz.
```
./mj.sh python/mujoco_walk.py                        # tripod, 12 s, prints speed / drift / tilt / torque
./mj.sh python/mujoco_walk.py --gait wave --speed 0.7
./mj.sh python/mujoco_walk.py --friction 0.3         # slippery floor
./mj.sh python/mujoco_walk.py --gif build/plots/walk.gif
./mj.sh python/mujoco_walk.py --view                 # watch in the MuJoCo window
```
Results (yaml values, flat floor, step 40 mm, height 15 mm): tripod at 0.5 cycles/s walks 40.2 mm/s = 0.20 body
lengths/s, the gait maths predicts 40.0. Wave at 0.7 cycles/s: 35 mm/s = 0.17 L/s. Both beat the 0.15 L/s promise.
No sideways drift (about 1 mm), tilt under 1 deg. Femur servo peak 53% of stall (tripod 0.5), 61% (wave 0.7).
Friction made no difference down to 0.05 on flat ground: steady walking needs almost no grip. It will matter for
climbing, turning and slopes. The wave gait at 0.85-1.0 cycles/s pushes a femur servo to 94-96% of stall (peaks, not
the average), probably from the sharp start and stop of the swing; smoothing the swing path is a candidate fix.
Limits of this check: the MuJoCo model has no leg-to-body collisions (the yaml's coupled table stands in for them),
so poses outside the table (for example body height 40 mm) still "walk" in MuJoCo but would collide in reality.
The model is quasi-static: servos are ideal position servos with the yaml's torque cap, no backlash, no battery sag.
What the yaml gives MuJoCo: masses and inertias, joint axes and limits, servo stiffness/damping/torque cap,
friction, foot and shin shapes. What I had to assume: inertias are about each link's centre of mass; the torso
collision shape is a box around both plates (the yaml has only an STL file); the legs are drawn as thin capsules.

## How the leg math works (short)
- Three joints per leg: coxa (turns the leg left/right), femur (lifts the knee), tibia (swings the foot).
- Forward kinematics (FK): joint angles in, foot position out.
- Inverse kinematics (IK): foot position in, joint angles out. This is what a gait needs.
- Positions are in the leg frame: x outward, y left, z up. Units: metres and radians.
- Zero pose: leg straight out, femur horizontal, tibia straight down.

## Using it from C
```c
#include "hexplorer/kinematics.h"

hx_joints q;
hx_vec3 foot = {0.0425, 0.0135, -0.0681};
if (hx_leg_ik(HX_LEG_FL, foot, &q) == HX_OK &&
    hx_check_limits(q, HX_DEFAULT_MARGIN) == HX_LIMITS_OK) {
    /* q.q1, q.q2, q.q3 are safe to command */
}
```

## Known limits
- Wave gait at the defaults is slow: 0.12 body lengths/s (tripod 0.20). Raise speed or step length to go faster. This is simulated geometry only, not a measured robot speed.
- The "body height" slider uses the yaml's femur-height range (30-55 mm). The config file's body_height range (-50 to +30 mm) belongs to the old design and was not used.
- From the standing pose (femur axis 45 mm above ground) the foot can lift about 15-18 mm before the femur or tibia leaves its limits (5 deg margin). The old config default of 30 mm did not fit; since 2026-12-06 the config itself says max = default = 15 mm.
- The IK assumes the foot is in front of the hip axis. A few odd poses the CAD table allows (foot up to about 6 mm behind it) cannot be solved. They are far from walking.
- geometry.yaml is now v1 (measured servo, from M1); some values are still estimates. The femur servo is near its torque limit beyond 25-30 mm reach.


## M1's real CAD model in MuJoCo
M1's model (real STL meshes) is the **default** in every MuJoCo command. My own simple model (shapes generated from
`geometry.yaml`) is still there: add `--my-model` to use it.
```
./mj.sh python/mujoco_walk.py --view               # M1's CAD model (default)
./mj.sh python/mujoco_walk.py --view --my-model    # my simple model
```
(`--m1-model` still works but changes nothing.) Where M1's model is looked for, in this order: `geometry/models/hexplorer.xml`
next to `m4-demo/`, `../m1-demo/geometry/models/` (the combined demo), a local copy in `m1_model/` (git-ignored).
If none is found the command stops with a message that says so.
Same walking code, same actuator names; the walk gives the same results on both models (40 mm/s, femur peak 54% of stall).

## Turning, backward, climbing, maze with legs (MuJoCo)
```
./mj.sh python/mujoco_walk.py --step-length -0.04                  # walk backward
./mj.sh python/mujoco_walk.py --step-length 0 --turn 15            # turn in place, 15 deg per step (left)
./mj.sh python/mujoco_walk.py --body-height 0.055 --step-height 0.026 --step-up 23 --seconds 25   # climb a 23 mm (0.3 H) step
./mj.sh ../laptop/behavior/maze_walk.py --width 4 --height 3 --seed 2          # the maze plan, walked by the legs, with the maze walls in the physics
./mj.sh python/mujoco_selfright_try.py                              # old experiment: self-righting (cancelled)
```
Add `--view` to any walk to watch it. Turn limits: turn in place is fine up to 20 deg per step; with 40 mm steps even 5 deg breaks the joint limits, so curves use short steps.
`maze_walk.py` walks one cell with 5 gait cycles and turns until the IMU yaw matches. The maze walls are boxes in the physics (10 mm thick, 100 mm high, one on every closed cell side). It checks the position error against the corridor tolerance and counts the physics steps in which any robot part touched a wall (must be 0). `--no-walls` leaves them out.

## More guides
- `DEMO_GUIDE.md`: how to present the four demos (commands, what to say, what to expect).
- `STUDY.md` (English) and `STUDY_TR.md` (Türkçe): what everything does, how to learn M4 from this code, and 30 questions a professor could ask with answers.
- `STATUS.md`: done, not done, open points. `GEOMETRY_REVIEW.md`: notes for M1.
