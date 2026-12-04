# m4-demo: file structure (what every file is and does)

M4 = gait, kinematics and behavior (Ali's module). In simulation only:
1. **Leg kinematics in C17** (FK, IK, joint limits, frame conversion), read from `geometry.yaml`, tested with GoogleTest against M1's 762-row oracle;
2. **Gaits and the parameter manager in Python** (tripod and wave, five live parameters with range check, joint-limit guard, safe-moment changes), calling the C code;
3. **Demos**: step-cycle plot, gait animation with sliders, MuJoCo physics (stand, walk, turn, climb), parameter demo;
4. **Behavior**: random loop-free maze, left-wall-following, and the plan walked by the legs in MuJoCo with the maze walls in the physics.

Runs and tests **alone**: `./run_tests.sh` (C tests, 56 gait/physics tests, 13 behavior tests). Demo commands are run **from `gait/`** (see `DEMO_GUIDE.md`; the maze code is in the neighbour `../laptop/behavior/`).

Legend: **[RO]** read-only copy (`gait/geometry.yaml` is M1's file and is **never edited by hand**), **[GEN]** generated/built (not committed).

## Tree

```
m4-demo/
├── README.md  DEMO_GUIDE.md  STATUS.md  GEOMETRY_REVIEW.md  STUDY.md  STUDY_TR.md
├── run_tests.sh
├── config/                      [RO] network.yaml  gait_params.yaml  battery.yaml  README.md
├── gait/                        the motion library and everything that uses it (run commands from here)
│   ├── CMakeLists.txt  mj.sh  .gitignore
│   ├── geometry.yaml            [RO] M1 v1 geometry (the file M4's code reads)
│   ├── data/ik_test_vectors.csv [RO] M1's 762-row oracle
│   ├── include/hexplorer/kinematics.h
│   ├── src/kinematics.c
│   ├── test/test_kinematics.cpp
│   ├── tools/                   gen_geometry.py  gen_mujoco.py  audit_geometry.py
│   ├── python/                  hexlib.py gait_path.py gait.py params.py
│   │                            step_cycle_plot.py gait_animation.py params_demo.py
│   │                            mujoco_stand.py mujoco_walk.py mujoco_selfright_try.py
│   │                            test_gait.py test_params.py test_mujoco_model.py
│   ├── m1_model/                local copy of M1's model (git-ignored, optional fallback)
│   └── build/                   [GEN] library, tests, generated header, plots, GIFs (git-ignored)
└── laptop/behavior/             maze.py  wall_follow.py  maze_demo.py  maze_walk.py  test_maze.py
```

## Documents and runner (top level)

| File | What it does |
|---|---|
| `README.md` | The M4 overview: the four demos, folder table, how to build and run everything, the known limits (wave gait 0.12 L/s at defaults, step length above about 50 mm breaks limits, the IK cannot solve feet behind the hip axis), the MuJoCo section (M1's CAD model is the default, `--my-model` for the simple one), turning/backward/climbing/maze commands, and a link list of the other guides. |
| `DEMO_GUIDE.md` | Script for the 10-minute M4 presentation: setup, one-sentence story, per demo the command, what to say, what to expect (e.g. `17 tests PASSED`, femur 10 to 41 deg, tibia -46 to -16 deg), and the backup GIFs. |
| `STATUS.md` | Where the work stands: done, not done, open points, to-do list with ticks. |
| `GEOMETRY_REVIEW.md` | M4's review of M1's `geometry.yaml` v1 for M1: crouch <= 0.6 H and the 0.8 H gap cannot be met, step height, short legs, servo torque, the cover changing H, four questions. Reproduce with `tools/audit_geometry.py` and `mujoco_stand.py --sweep`. |
| `STUDY.md` / `STUDY_TR.md` | Learning notes (what everything does, how to learn M4 from this code) and about 30 professor questions with answers, in English and Turkish. |
| `run_tests.sh` | Builds the C library with CMake and runs `ctest`; then `mj.sh -m unittest discover -s python` (gait + physics tests); then the behavior tests in `../laptop/behavior`. |
| `config/` | **[RO]** copy of the repo config. `gait_params.yaml` holds the five parameters' range and default (gait tripod/wave, step_height 0.01 to 0.06 default **0.015**, step_length default 0.04, speed 0.1 to 1, body_height offset). |

## `gait/` build and helper files

| File | What it does |
|---|---|
| `CMakeLists.txt` | Generates `hx_geometry.h` from `geometry.yaml` (via `tools/gen_geometry.py`) into `build/generated`; builds the static library `hexplorer_motion`, the **shared** library `libhexplorer_motion.so` that Python loads through `ctypes`, and the GoogleTest executable `test_kinematics` (registered with `ctest`). C17 for the library, C++17 for the tests. |
| `mj.sh` | Runs `python3` with MuJoCo available from a separate venv (default `~/venvs/mujoco`, override `MUJOCO_VENV`), without exporting anything. Use `./mj.sh python/...` for every MuJoCo script. |
| `.gitignore` | Ignores `m1_model/`, `MUJOCO_LOG.TXT`, `out.gif`, `out.png`. |
| `geometry.yaml` | **[RO]** M1's v1 file, byte-identical to M1's. Never edit; all numbers in C and Python come from it. |
| `data/ik_test_vectors.csv` | **[RO]** M1's oracle (762 rows `leg,x,y,z,q_coxa,q_femur,q_tibia,status`). The C test checks every row. |

## `gait/include`, `gait/src`, `gait/test` (the C library)

| File | What it does |
|---|---|
| `include/hexplorer/kinematics.h` | Public C API. Leg frame: origin on the coxa axis, x out, y left, z up; zero pose (coxa straight out, femur horizontal, tibia down); signs coxa + = CCW from above, femur + = knee up, tibia + = foot outward. Functions: `hx_leg_fk(leg, q, &foot)`, `hx_leg_ik(leg, foot, &q)`, `hx_check_limits(q, margin_rad)` (joint limits incl. the coupled femur/tibia table, with a margin, default 5 degrees), `hx_body_to_leg` and `hx_leg_to_body` (frame conversion using the hip position and yaw). Status codes `hx_status`: `HX_OK`, `HX_ERR_BAD_LEG`, `HX_ERR_UNREACHABLE`. |
| `src/kinematics.c` | The implementation (about 100 lines): the closed-form IK `u = sqrt(x^2+y^2-l^2)`, `q1 = atan2(y,x) - atan2(l,u)`, `r = u - 0.02`, `h = z + femur-axis offset`, `sin q3 = (r^2+h^2-Lf^2-Lt^2)/(2 Lf Lt)`, `q2 = atan2(h,r) - atan2(-Lt cos q3, Lf + Lt sin q3)`; all lengths from the generated header. |
| `test/test_kinematics.cpp` | 17 GoogleTest cases in 9 groups: `Geometry` (values come from the yaml, tripod groups), `FK` (zero pose, sign conventions), `IK` (hand checks: nominal stance r 22.5 mm / h -45 mm gives femur 11.6, tibia -25.4 deg, crouch h -30 mm gives 40.9 and -46.0; same result on left and right legs; unreachable; bad leg), `RoundTrip` (joints to foot to joints and back, about 19,000 cases), `Limits` (nominal and crouch inside, coxa, femur margin, the coupled table), `Frames` (body/leg conversion), and `Oracle.M1TestVectors` over all 762 CSV rows. |

## `gait/tools/`

| File | What it does |
|---|---|
| `gen_geometry.py` | `gen_geometry.py <geometry.yaml> <out.h>`: writes the C header `hx_geometry.h` (hip positions, yaws, link lengths, offsets, limits, coupled table). The yaml is only read. |
| `gen_mujoco.py` | `build_xml(geometry)`: builds a **simple-shape** MuJoCo model of the whole robot (18 joints and 18 actuators with the yaml's servo kp, damping, armature and 0.216 N*m torque cap; masses and inertias from the yaml; total 0.80778 kg). Used as "my model" (`--my-model`) and by `integration/mujoco_robot.py`. |
| `audit_geometry.py` | Read-only audit of the yaml against the project promises (standing height H, crouch, gap, climb, lowest pose, sensor height...); prints the tables used in `GEOMETRY_REVIEW.md`. Needs the built library. |

## `gait/python/` (gaits, parameters, demos, tests)

| File | What it does |
|---|---|
| `hexlib.py` | Python access to the C library through `ctypes` (`fk`, `ik`, `check_limits`, `body_to_leg`, `leg_to_body`) and to `geometry.yaml` (`GEOMETRY`, `LEG_ORDER`, `nominal_foot`, `gait_defaults` which reads the config defaults). The maths lives only in C. |
| `gait_path.py` | `foot_target(leg, phase, step_length, step_height, duty, femur_height, yaw_step)`: one foot's path over one cycle (0..1). Stance is a straight slide backward relative to the body; swing is a half ellipse with eased forward motion (zero speed at lift-off and touchdown) and a `sin^1.5` lift; negative step length walks backward; `yaw_step` turns in place or curves. |
| `gait.py` | Six legs: `gait_timing` (tripod duty 0.5, groups A and B from the yaml half a cycle apart; wave duty 5/6 with one leg up at a time, rear to front via `WAVE_ORDER`), `body_speed`, `leg_states(phase, gait, L, H, femur_height, yaw_step)` returning for each leg the foot position, the joint angles from the C IK, and a status (limit violation). Pure functions, no drawing. |
| `params.py` | **P6.** The five parameters (gait, step_height, step_length, speed, body_height) and `ParameterManager`: range check against `config/gait_params.yaml` (clamps and says why; the ripple target is refused); limit guard (a whole gait cycle at 240 phases and every body height on the way must stay inside the joint limits: step height is lowered first, then step length; it remembers what was asked, so a step comes back when there is room); safe moments (new step length/height taken by each leg at its own mid-stance, gait type only after a stop with all six feet down, body height at 80 mm/s). Also `settle()` and `measure()` helpers. |
| `step_cycle_plot.py` | **Demo 2.** Plot of one foot's path and the three joint angles over a cycle with the limits drawn; options `--leg`, `--step-length`, `--step-height`, `--no-show`; saves to `build/plots/step_cycle_<leg>.png` (or `--out`). |
| `gait_animation.py` | **Demo 3.** matplotlib top view of the robot walking tripod or wave with five sliders (gait, step height, step length, speed, body height), a gait diagram and a limit warning; headless options `--snapshot T out.png` and `--gif out.gif`. |
| `params_demo.py` | Demo for P6: a table of each parameter's visible effect plus `build/plots/params_effect.png`; `--no-plot`; `--physics` also measures the same settings on the MuJoCo robot (about 1 minute). |
| `mujoco_stand.py` | MuJoCo stand: `load_model(source, step, walls)` (**M1's CAD model by default**, `"mine"` = generated; searched in `m4-demo/geometry`, `../m1-demo/geometry`, then `gait/m1_model`), `add_geoms/step_geom/wall_geoms` (climbing step and maze walls as boxes), `stand_angles`, `place`, `stand(...)` and the `--sweep` of stance reach, `--tripod A|B` three-leg stance, `--view`, `--my-model`. Reports height, tilt, foot contacts, servo torque (% of stall). |
| `mujoco_walk.py` | MuJoCo walk: `Walker` (the gait drives the physics at 50 Hz control, 500 Hz physics; counts wall contacts when `walls=` is given), `walk()`, `report()`, `make_gif()`, `view()`. Options `--gait`, `--step-length` (negative = backward), `--step-height`, `--speed`, `--body-height`, `--friction`, `--turn DEG`, `--step-up MM`, `--gif`, `--view`, `--my-model`. |
| `mujoco_selfright_try.py` | **Cancelled** experiment kept as a record: 96 open-loop pushes to roll the robot back from its side; none worked (self-righting was dropped by the team). |
| `test_gait.py` | 9 tests: tripod groups swing together, wave has one leg up at a time rear to front, no foot slip in stance, all poses in limits at defaults, speed formula. |
| `test_params.py` | 19 tests: each parameter's visible effect measured on the feet; range clamps; limit guard; safe moments; random 25-50 s request sequences with gait switches (no foot faster than 0.6 m/s per tick, no pose outside the limits). |
| `test_mujoco_model.py` | MuJoCo tests: the generated model equals the C forward kinematics to 9 decimals for 1,200 random poses, zero pose, mass equals the yaml, joint ranges, torque cap, collides only with the floor; stands on 6 and 3 legs (floor force = weight within 2%, femur torque vs hand calculation); tripod forward/backward/turn, wave and slippery floor on **M1's model**; the same walk on **both models** agrees; climbs 23 mm with a raised body; the maze walked by the robot stays in the corridor with **0 wall contacts**; wall detection (a wall in the way is touched and stops the robot); default model is M1's; wall geometry follows the tree structure. |

## `laptop/behavior/` (maze and wall following)

| File | What it does |
|---|---|
| `maze.py` | `Maze(width, height, seed, cell_m=0.35)`: a loop-free maze (spanning tree carved by depth-first search), cell (x, y), directions N E S W; `sense(x, y, heading)` gives the simulated front/left/right ToF distances (cap = the yaml's ToF range); `wall_segments()` returns every closed cell side (incl. the border) as a segment in metres, used to build physics walls; the goal is the cell farthest from the start by path length. |
| `wall_follow.py` | `decide(front, left, right, cell_m)`: left turn if the left is open, else forward, else right, else turn back (only three distances, like the real sensors); `run(maze)` drives a simulated robot to the goal and returns the key points, moves, turns. |
| `maze_demo.py` | **Demo 4.** Animated maze window with buttons (pause, restart, new maze); `--seed --width --height`, `--snapshot`, `--gif`. |
| `maze_walk.py` | The plan walked by the legs in MuJoCo: one cell = tripod steps of 35 mm for 5 cycles, turns in place with an IMU-yaw feedback controller; `world_walls(maze)` places the maze walls in the robot's start frame and `run()` reports position error against the corridor tolerance and the count of physics steps with wall contact; `--no-walls`. Example 4x3 maze: 10 moves, 7 turns, 175 s, worst position error 35 mm vs 47 mm, 0 wall contacts. |
| `test_maze.py` | 13 tests: mazes are trees and fully connected, sensor readings, decisions, goal reached in 125 random mazes, never walks through a wall, gives up instead of looping. |

## What is not here

M4 has no `interfaces/` copy (it needs only `config/` and `geometry.yaml`). M5 carries its own copies (`m5-demo/gait/`) of `python/{gait,gait_path,hexlib}.py`, `include/`, `src/`, `tools/gen_geometry.py` and `geometry.yaml`; `integration/tests/test_contract.py` checks they stay byte-identical to the files here.
