# Status (updated 2026-12-02, ready to push)

## Genel demo: M4 + M5 + MuJoCo behind UDP (new, 2026-12-02, not committed)
`genel-demo/` (read `genel-demo/README.md`): M5's demo app (PR #1 by Mehmet, copied unchanged into `genel-demo/m5-demo/`)
runs on M4's gait code, and **MuJoCo is now a third virtual robot behind the real UDP protocol**
(`genel-demo/integration/mujoco_robot.py`, `python genel_demo.py --robot mujoco`). Checked: M5's 33 tests pass, 5 new MuJoCo robot tests
pass, physics speed 40.1 mm/s vs 40.0 predicted, dashboard shows the twin at 26 Hz, autonomous mode (stand-in behavior)
turns at the arena wall. Not done: the maze loop through UDP (needs a `cmd_auto` wall-follower and a maze arena), and
nobody has looked at it in a real app window yet. Findings for M5 are in the README (numpy missing from requirements,
30 mm step height default, two definitions of standing height).

M3 added (PR #2 by Ahmet, copied unchanged into `genel-demo/m3-demo/laptop|firmware|tools`; my parts in `genel-demo/m3-demo/`, see its
README): ESP32 sketches for M3 demo 1 (MPU6050 tilt and flip) and demo 3 (two VL53L0X wall distance and angle), a live wall reader,
and `m3_bridge.py`, which feeds M5's real telemetry to M3 (PR #2's own bridge loop reads the old schema and always answers
`unknown`) and corrects for the standing height (otherwise flat floor looks like a ledge at M5's default stance).
`python genel_demo.py test-m3`: 14 + 76 tests pass. **The sketches have not been run on real hardware.**

M2 firmware added (`genel-demo/m2-demo/`, see its README): the robot-side firmware core (UDP validation and clamping, watchdog,
state machine, battery and e-stop safety, calibration and joint limits to PCA9685 ticks, one servo write before sensors every tick),
the ESP32 layer (PCA9685, 7 VL53L0X, MPU6050, INA226, Wi-Fi, two cores), and a host simulator that runs the same core as a UDP
server: `python genel_demo.py --robot firmware`. `python genel_demo.py test-m2`: 781 C++ checks + 10 tests through M5's real bridge
(stand pose 549 ms after the last command in the link-loss test, promise 1000 ms; dashboard e-stop 31 ms). **The ESP32 layer is only
compiled against stubs, never run on a board; gait is M2's stub (stand/sweep), M4's library is not linked in.** Open points for the
team (README): 2S vs 3S battery, MG90S vs MG996R, STOP action = held e-stop, fault bits 7-10, GPIO map proposed.

## Geometry v1 update
M1 published geometry.yaml **v1** (measured MG90S, the design being printed) on main. I copied it unchanged into
`geometry.yaml`, and copied M1's `ik_test_vectors.csv` into `data/` (it is now the official test oracle).
Changes that matter for M4: femur axis 31.6 mm below the body origin (was 23.1), foot lateral offset 14.5 mm (was 13.5),
body 47.7 mm tall, coupled-limit rows femur +45 and +60 changed, mass 0.812 kg. Nothing was hard-coded, so the code
followed automatically; only 3 test constants were old. Result: all 762 oracle rows pass, 17 C tests and 44 Python
tests pass, plots and GIFs regenerated. Walking: tripod 101% of predicted speed, no limit violations, femur torque
peak 54% of stall. Standing height is now H = 76.6 mm (plate top). Step height must stay <= 15 mm (the smoother swing path of the last step costs 1 mm) at the standing
height (5 deg margin); default 15 mm still fits. The M1 review (GEOMETRY_REVIEW.md) is now rewritten for v1; its main
points still hold on v1 (crouch to 0.6 H = 46 mm needs a 14 mm femur axis, yaml minimum is 30 mm).

## Demo progress
| # | Demo | State |
|---|---|---|
| 1 | Leg IK/FK with tests | Done. 17 C tests pass, including all 762 M1 oracle rows. |
| 2 | Foot step-cycle plot | Done. Run `python3 python/step_cycle_plot.py`. |
| 3 | Gait animation, 5 live parameters | Done. Run `python3 python/gait_animation.py`. |
| 4 | Maze wall-following | Done. Run `python3 ../laptop/behavior/maze_demo.py`. |
| P6 | Five gait parameters with a parameter manager (spec S5) | Done. `python/params.py` (range check, joint-limit guard, changes only at safe moments), 19 tests, demo `python/params_demo.py` (table, picture, `--physics`). |
| + | MuJoCo physics (bonus) | Done: model from the yaml and M1's CAD model, stands, walks (tripod, wave, backward, turning), climbs a 0.3 H step, runs the maze plan. Self-righting not solved. |

## Done
- **P6, five parameters (2026-12-03):** `python/params.py` is the parameter manager of the M4 spec (S5). Range check against `config/gait_params.yaml` (clamps and says why; the ripple target is refused); limit guard (a whole gait cycle at 240 phases and at every body height on the way must stay inside the joint limits: step height is lowered first, then step length; it remembers what was asked, so a step comes back when there is room); safe moments (new step length/height taken by each leg at its own mid-stance, gait type only after a stop with all six feet down, body height at 80 mm/s). Tests: 19 (each parameter's visible effect measured on the feet; 4 random 25-50 s sequences with gait switches: no foot ever faster than 0.6 m/s per tick and no pose outside the limits; six more seeds checked by hand: 0 bad poses, worst foot speed 0.44 m/s). `params_demo.py --physics`: MuJoCo speed matches the gait maths for every setting (17.8 vs 18.0 mm/s at speed 0.3, 39.7 vs 40.0 mm/s at 40 mm steps).
- MuJoCo step 3: `python/mujoco_walk.py`. The demo-3 gait drives the physics model at 50 Hz. Tripod 0.5 cycles/s: 40.2 mm/s (0.20 L/s), the gait maths predicts 40.0; wave 0.7 cycles/s: 35 mm/s (0.17 L/s). No drift, tilt < 1 deg, femur peak 53-61% of stall. 3 new tests (35 Python tests in total).
- geometry.yaml review: `tools/audit_geometry.py` and `GEOMETRY_REVIEW.md` (for M1). Main finding: crouch <= 0.6 H and the 0.8 H gap cannot be met with these numbers (lowest pose = 78% of H, sensors 93 mm high); legs are short; climbing 0.3 H only with a raised body.
- MuJoCo step 2: `python/mujoco_stand.py`. The robot stands: six legs hold 44.5 mm (target 45), tilt 0.05 deg, worst servo 13% of stall. Three legs (tripod stance): worst femur servo 34% of stall at 22.5 mm reach, 46% at 30 mm, 62% at 40 mm; no servo reaches the cap. 4 new tests (32 Python tests in total): stands on 6 and 3 legs, floor force equals weight within 2%, femur torque matches weight/6 x reach within 15%.
- MuJoCo step 1: `tools/gen_mujoco.py` builds the model from geometry.yaml (18 joints, 18 servos with the yaml's kp, damping, armature and 0.216 N*m cap, total mass 0.80778 kg = yaml). 6 new tests (28 Python tests in total): for 1,200 random poses on all 6 legs the MuJoCo foot position equals the C forward kinematics to 9 decimals; zero pose, mass, joint ranges, torque cap, and "robot collides only with the floor". Rendered the standing pose to check it looks right.
- Demo 4: random loop-free mazes, simulated front/left/right distance sensors, left-wall-following behavior, animation with buttons. 13 new tests (22 Python tests in total, all pass): mazes are trees and fully connected, sensor readings correct, decisions correct, goal reached in 125 mazes, never walks through a wall, gives up instead of looping forever.
- Demo 3: tripod and wave gaits on all 6 legs, animation with 5 controls, gait diagram, limit warning. 9 Python tests pass (tripod groups swing together; wave has one leg up at a time, rear to front; no foot slip in stance; all poses in limits at defaults).
- Bug found by a test and fixed: the wave gait first ran front to rear (phase offset sign).
- Demo 2: Python calls the real C code, draws the foot path and the joint angles. Checked: 0 unreachable points and 0 limit violations at 15 mm step height (leg ML and others).
- Shared library target added to CMake so Python can use the C code.
- Generator: geometry.yaml -> C header (no hard-coded numbers).
- FK, IK and limit check in C17.
- Tests: your hand checks (11.6/-25.4 and 40.9/-46.0), zero pose, signs, all 6 legs, about 19,000 round trips, unreachable points, limit table.

## Not done
- Self-righting: **cancelled** by decision (stronger servos cost too much). My one experiment (`python/mujoco_selfright_try.py`, 96 open-loop pushes) did not right the robot, which fits that decision.
- Climbing works only with a raised body (see "Done in the last step"). A 30 mm step blocks it.
- Turning together with 40 mm steps breaks the joint limits (turn in place is fine up to 20 deg per step; with 20 mm steps up to 15 deg per step). Curves are done with short steps.
- The matplotlib sliders are tested headless (every control, extreme values); I have not tried them by hand on your screen.

## Done in the last step (2026-12-02, after the push)
- **Frame conversion in C:** `hx_body_to_leg` and `hx_leg_to_body` (+ test), also in Python (`hexlib.body_to_leg`, `leg_to_body`). 17 C tests.
- **Smoother swing:** forward motion eases in and out, the lift is `sin^1.5`. Result on MuJoCo: wave at 0.85 cycles/s: femur peak 71% of stall (was 94%) at 0.21 body lengths/s; tripod peak 46% (was 54%). Wave at 1.0 cycles/s still reaches the cap (100%).
- **Backward walking:** negative step length. Result: -38 mm/s, 96% of the predicted speed, no drift.
- **Turning:** `--turn DEG` per step. Turn in place at 15 deg per step: 14.5 deg/s, the maths predicts 15.
- **Climbing:** `--step-up MM`. With the body at 55 mm and 26 mm step height, the robot climbs 20, 23 (= 0.3 H, the promise) and 26 mm steps; a 30 mm step blocks it. Test included.
- **Maze + legs:** `../laptop/behavior/maze_walk.py`. The wall-following plan is walked by the tripod gait (35 mm steps x 5 cycles per cell, turns in place with IMU-yaw feedback). 4x3 maze: 10 moves, 7 turns, 175 s, worst position error 32 mm (corridor tolerance 47 mm), heading error 0 deg. Without yaw feedback the error grew to 177 mm and the robot would have hit a wall. Test included.
- 44 Python tests, 17 C tests: all pass.

## Open points
- **The cover changes H.** Today's design is naked. H is floor to top of the body in the stand pose, so the final covered robot has a larger H (about 95 mm if the cover just hides the hip servos). The promises are ratios (crouch <= 0.6 H, gap <= 0.8 H, climb 0.3 H). The cover raises the crouched height by the same amount, so crouch and gap get harder, not easier (lowest pose is 80% of H naked, 84% with a cover over the servos; promise 60% and 80%). Climbing 0.3 H grows from 23 mm to 28.5 mm, more than the 26 mm I tested. `python3 tools/audit_geometry.py` prints the table (section 1b). The team should fix how H is defined (naked or covered) before the numbers are used. Details in GEOMETRY_REVIEW.md section 7.
- **geometry.yaml (v0 numbers; v1 note above) vs the project promises** (details in GEOMETRY_REVIEW.md): crouch <= 0.6 H and the 0.8 H gap not reachable; step height 20-30 mm only with a raised body; legs 36 + 53.8 mm are short (old draft 80 + 120); all 18 servos are MG90S (0.216 N*m) while the docs wanted stronger ones on load-bearing joints. These are M1 decisions; the review note has 4 questions for them.
- **Torque margin vs the yaml warning.** The yaml says the femur servo nears its limit beyond 25-30 mm reach at 0.8 kg. In MuJoCo with the datasheet torque (0.216 N*m) it is only 46% at 30 mm in a static 3-leg stance. The warning would hold if the real servos give about half the datasheet torque (the yaml itself says real units are often lower, to be measured) or if walking adds dynamic load. So the demo shows margin on paper, not proof. The torque test needs the single-leg stand (M1/M2) to settle it.
- MuJoCo: two models. M1's official CAD-mesh model (**default since 2026-12-04**) and mine (generated from the yaml, simple shapes, `--my-model`). The walk gives the same numbers on both, which cross-checks my physics assumptions (inertia about the COM, servo kp/damping).
- MuJoCo venv has no PyYAML. `mj.sh` is the workaround (system python + venv packages). Cleaner alternative: `pip install pyyaml` in the venv.
- At zero pose (femur horizontal, tibia straight down) the feet are 53.8 mm below the femur axis, so the nominal 45 mm standing height needs bent legs (IK gives femur 11.6, tibia -25.4 deg).
- Wall following in the demo takes about 10 minutes of simulated walking at 40 mm/s for an 8x6 maze (66 moves, 23 m). That is the tripod default speed, so it is slow by design; a faster setting is possible.
- The maze goal is the cell farthest from the start by path length, which is often physically close to the start (that is why the run looks long).
- **Crouching does not work yet.** At body height below 45 mm the legs leave their limits (35 mm: 190 of 600 tripod poses bad; 30 mm: even 5 mm step height fails with 40 mm steps). Shorter steps may fit; not studied. The yaml says crouch range is 30-55 mm, so M1 or you should know the crouch gait needs smaller steps.
- Step length above about 50 mm breaks limits (60 mm: 56 bad poses). The config allows 80 mm.
- Wave gait at default settings reaches 0.12 body lengths/s, below the 0.15 pass criterion; tripod reaches 0.20. Raising speed to 0.7 cycles/s gives 0.165 for wave.
- **Step height:** DECIDED (2026-12-06): config/gait_params.yaml now has step_height max 15 mm, default 15 mm, in every module copy. (Before: config said default 30 mm, max 60 mm.) The old text: config said default 30 mm, but from the standing pose the leg reaches its limits at about 20 mm (femur hits 60 deg). Safe value found: 15 mm. Options: lower the config default, raise the body, or ask M1 whether the table can be extended. Needs a decision before demo 3, because step height is one of the 5 live parameters.
- The swing path is smooth now (eased). The stance-to-swing change still has a speed step: the foot is slow at lift-off after sliding at body speed.
- The corner legs (FL etc.) move partly in and out along the leg, so they use more reach than the middle legs. Check at demo 3.
- IK cannot solve feet behind the hip axis (see README).
- gait/README says C++17, CLAUDE.md says C17. Ask the team later.
- data/ik_test_vectors.csv now exists (M1 v1) and is the oracle: 762 of 762 rows pass.

## Git
Nothing committed yet. New files: CMakeLists.txt, README.md, STATUS.md, include/, src/, test/, tools/, python/.
Waiting for your OK before any commit.

## To do next
- [ ] Send GEOMETRY_REVIEW.md to M1 (crouch 0.6 H, 0.8 H gap, step height, short legs, servo torque).
- [x] Step-height default is now 15 mm in all 5 copies of config/gait_params.yaml (done 2026-12-04; the legs only allow about 15 mm at the standing height).
- [x] M1's model is the default now (`--my-model` for mine), done 2026-12-04; found in `../m1-demo/geometry` too, so it works on a fresh clone.
- [x] Smooth swing path, turning, backward walking, climbing, maze + legs (done 2026-12-02).
- [x] Self-righting: CANCELLED (servo cost: no stronger servos). Not a promise any more.
- [ ] Ask M1/the team how H is defined with the cover on (see open point on the cover).
- [x] Walls in the physics model for the maze run (done 2026-12-04: 4x3 maze, seed 2, 20 wall boxes, 0 wall contacts, worst position error 35 mm vs 47 mm tolerance).
- [ ] Curves with long steps.
- [ ] Teammates: C17 (CLAUDE.md) or C++17 (gait README)?
- [ ] Use a different geometry later: replace `geometry.yaml` with M1's new file, `cmake --build build && ctest`: everything follows.
