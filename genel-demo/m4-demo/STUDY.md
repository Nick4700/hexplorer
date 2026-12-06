# Study notes: M4 gait, kinematics and behavior (detailed)

Turkish version: `STUDY_TR.md`. Demo script: `DEMO_GUIDE.md`. Status: `STATUS.md`. Review for M1: `GEOMETRY_REVIEW.md`.

How to use this file: Part A explains the ideas, Part B walks through the code file by file, Part C is the results and
the honest limits, Part D is a list of questions a professor could ask, with answers, Part E is a learning plan and
Part F a glossary. Read A to C once, then practice D out loud. Every number here was measured on geometry v1
(M1, 2026-12-01); re-run the commands to check them.

---------------------------------------------------------------------------------------------------

# PART A: THE IDEAS

## A1. What M4 is and what the demo proves
M4 is the "legs brain" of the Hexplorer hexapod (a six-legged robot with 18 servos). It does three jobs:
1. **Kinematics.** Convert between a foot position and the three joint angles of a leg (`src/kinematics.c`).
2. **Gait.** Decide when each of the six legs lifts, where it lands, and how the body moves (`python/gait*.py`).
3. **Behavior.** Decide where the robot goes from distance sensors (`../laptop/behavior/wall_follow.py`, `maze.py`).

No robot exists yet. The demo shows that each of these works alone, in simulation:

| Demo | What it shows | Command |
|---|---|---|
| 1 | Leg IK/FK with tests | `./build/test_kinematics` |
| 2 | Foot step cycle plot | `python3 python/step_cycle_plot.py --leg ML` |
| 3 | Tripod/wave animation, 5 live parameters | `python3 python/gait_animation.py` |
| 4 | Maze wall-following | `python3 ../laptop/behavior/maze_demo.py --seed 3` |
| + | Physics (MuJoCo): stand, walk, turn, climb, maze with legs | `./mj.sh python/mujoco_walk.py --view` |

## A2. The robot in 60 seconds
- Six legs, three joints each: **coxa** (swings the leg sideways, axis up), **femur** (lifts, axis sideways), **tibia** (the lower leg, axis sideways).
- Legs are named FL, ML, RL (left side, front to rear) and FR, MR, RR (right side). Hips: front (+0.070, ±0.046 m), middle (0, ±0.064), rear (-0.070, ±0.046). Leg yaws are ±45°, ±90°, ±135°.
- Sizes (from `geometry.yaml`, written by M1): femur 36 mm, tibia 53.8 mm, the femur axis is 20 mm out and 31.6 mm below the hip axis, and the foot plane is shifted sideways by 14.5 mm (+ on the right, - on the left).
- Zero pose: coxa straight out, femur horizontal, tibia pointing straight down.
- Sign conventions: coxa + = counter-clockwise seen from above; femur + = knee up; tibia + = foot swings outward.
- Servos: 18 x MG90S, stall torque 0.216 N*m (datasheet at 6 V). Mass 0.812 kg. Body about 203 x 179 mm.
- Tripod groups: A = FL, MR, RL; B = FR, ML, RR. The three legs of one group always swing together.
- Frames: **body frame** (origin at the body centre, x forward, y left, z up) and **leg frame** (origin on the coxa axis, x outward). `hx_body_to_leg` / `hx_leg_to_body` convert between them.

## A3. Kinematics, derived step by step
**FK** (angles to foot). In the leg's own plane (after the coxa turn) the femur points at angle `a = q2` above horizontal and the tibia direction is `(sin b, -cos b)` with `b = q2 + q3`:
```
px = 0.02 + Lf cos(a) + Lt sin(b)          pz = -0.0316 + Lf sin(a) - Lt cos(b)
x = cos(q1) px - sin(q1) l                  y = sin(q1) px + cos(q1) l          z = pz        (l = foot lateral offset)
```
**IK** (foot to angles), `hx_leg_ik`. Closed form, no iteration:
1. The foot plane is shifted by `l`, so the distance in the plane is `u = sqrt(x² + y² - l²)`. If the square root argument is negative the foot is closer to the hip axis than its own plane: unreachable.
2. Coxa: `q1 = atan2(y, x) - atan2(l, u)`. (Without the `atan2(l, u)` term the coxa would be about 19° wrong at the standing pose. This is the one place where the project documents' formula differs from this robot.)
3. Reduce to a flat two-link arm: `r = u - 0.02` (horizontal distance from the femur axis), `h = z + 0.0316` (height relative to the femur axis).
4. The law of cosines gives the knee: `sin q3 = (r² + h² - Lf² - Lt²) / (2 Lf Lt)`. If the right side is outside [-1, 1], the target is too far or too near: unreachable. We take the knee-up solution (the other branch would bend the leg backwards).
5. Femur: `q2 = atan2(h, r) - atan2(-Lt cos q3, Lf + Lt sin q3)`.

Hand check from CLAUDE.md, verified in the tests: r = 22.5 mm, h = -45 mm gives q2 = 11.6°, q3 = -25.4°. This is the standing pose of every leg.

Why closed form: it is a handful of `sqrt`, `atan2`, `asin` calls: fast and deterministic, so the ESP32 can run all six legs every control tick. There is no singularity inside the usable workspace.
Known limit: the IK assumes `u > 0`; a foot behind the hip axis cannot be solved (the table allows up to about 6 mm behind; this is documented).

**Joint limits** (`hx_check_limits`): coxa ±35° (hard); femur -45° to +60°; tibia -60° to +50°; and a **coupled table** of 8 rows (femur angle -> allowed tibia range), because some femur/tibia pairs make the links collide. Between two rows we use the intersection of both rows (the safe choice). On top we keep a **5° margin** on femur and tibia, so servos never sit at the edge.

## A4. Gaits
- **Phase**: each leg has a phase that runs 0 to 1 per cycle. Phase below the **duty** value means the foot is on the ground (stance), above it the foot is in the air (swing). Duty = fraction of the cycle on the ground.
- **Tripod**: groups A and B, phase offsets 0 and 0.5, duty 0.5. Always three feet on the ground. Fast.
- **Wave**: one leg at a time, order RR, MR, FR, RL, ML, FL, offset = -index/6, duty 5/6. Five feet always down. Slow but the most stable.
- **Foot path** (`python/gait_path.py`): stance = straight line backward (relative to the body); swing = forward on an eased curve, `u = -0.5 cos(pi t)` (zero speed at lift-off and touchdown) with lift `H sin(pi t)^1.5`. The first version with a plain sine lift broke the joint limits because the foot was already high while still far back.
- **Body speed** = step_length x frequency / duty. Tripod: 40 mm x 0.5 Hz / 0.5 = 40 mm/s = 0.20 body lengths/s (target >= 0.15).
- **Backward walking**: negative step length. **Turning**: `yaw_step` = body rotation per step; each foot also moves on an arc around the body centre (rotation by `yaw_step * u` in the body frame, then back to the leg frame). Turn rate = yaw_step x frequency / duty.
- **Body height** is the femur axis height above ground (30 to 55 mm, nominal 45 mm). Lower means the legs run out of range.

## A5. The five live parameters of demo 3
Gait type, step height, step length, speed, body height. Ranges come from `config/gait_params.yaml` and the yaml. The config default step height of 30 mm does not fit this robot (the legs reach their limits at about 15 mm from the nominal height), so the demo defaults to 15 mm. A foot turns red when a pose violates a limit.

### The parameter manager (P6, `python/params.py`)
The module spec asks for "five gait parameters, each with a visible effect" and a parameter manager that does "range checks" and "changes only at safe moments". `ParameterManager` does three things between a request and the legs:
1. **Range check.** Every value is clamped to `config/gait_params.yaml`; a value that is not a number is ignored; the ripple gait (a target, not built) is refused. Each change is reported in a note (protocol rule 5).
2. **Limit guard.** Whole gait cycle (240 phases) must stay inside the joint limits, at every body height the body passes on its way (the limits are not monotone in the height; the guard found a band 1% of the cycle wide that coarser sampling missed). Step height is lowered first, then step length. The manager keeps what was *asked* separately from what was *granted*, so a shortened step comes back when a later request leaves room.
3. **Safe moments.** A foot at mid-stance is at its nominal position whatever the step length and height are, so each leg takes new values there: no foot jumps. Speed only changes the clock rate. Body height moves at 80 mm/s, and only while every leg's current step values fit the next height. A new gait type waits for a stop: step length and height go to 0, all six feet stand at the nominal point, the gait switches, the old values return.

Visible effect, measured on the feet: gait type 3 legs in the air (tripod) vs 1 (wave); step height 12 -> 22 mm lift; step length 20 -> 40 mm stride and double body speed; speed 0.3 -> 0.6 cycles/s; body height -15 mm lowers the stance feet by 15 mm. On the MuJoCo robot the measured speed equals the gait maths for every setting.

## A6. Behavior: the maze
- Maze: loop-free (a tree), carved by depth-first search from a seed; goal = the cell farthest from the start by path length (BFS). Cell width 0.35 m (a demo assumption: the feet span about 0.256 m).
- Sensors: simulated front/left/right distances (time-of-flight, max range from the yaml). A wall next to the robot reads about half a cell, an opening reads a full cell or more.
- Rule `decide()`: if left is open turn left, else forward if open, else right, else turn back. Keeping a hand on the wall always reaches the goal in a loop-free maze, because the walls form one connected curve.
- `maze_walk.py`: the plan becomes gait commands (one cell = 5 cycles of 35 mm steps = 0.35 m; a turn = turning in place until the heading is right). A P controller on the simulated IMU yaw (turn rate = 1.0 x heading error) keeps it straight.

## A7. Why a "generator" and why MuJoCo
- **No hard-coded numbers**: `geometry.yaml` -> `tools/gen_geometry.py` -> `build/generated/hx_geometry.h` -> the C code. CMake runs the generator automatically. When M1 published v1, I replaced one file and everything followed. Only 3 test constants had old numbers.
- **Python calls the C code** through a shared library (`ctypes`), so plots and animations use the same code the robot would.
- **MuJoCo** is a physics engine. It adds gravity, contact, friction and servo torque limits. Two models: M1's CAD model (the default) and mine (`tools/gen_mujoco.py`, simple shapes, generated from the yaml, `--my-model`). They give the same walking numbers, which is a cross-check.

---------------------------------------------------------------------------------------------------

# PART B: THE CODE, FILE BY FILE

| File | What it does | Read it for |
|---|---|---|
| `geometry.yaml` | M1's numbers (v1). Never edit by hand. | where every number comes from |
| `tools/gen_geometry.py` | yaml -> C header with the `HX_*` constants and tables | the "no hard-coding" idea |
| `include/hexplorer/kinematics.h`, `src/kinematics.c` | FK, IK, limits, frame conversion (C17, about 100 lines) | A3 |
| `CMakeLists.txt` | builds the static lib, the shared lib for Python, and the tests | how the pieces connect |
| `test/test_kinematics.cpp` | 17 GoogleTest tests incl. M1's 762-row oracle | the proof |
| `python/hexlib.py` | ctypes wrapper + yaml access + `nominal_foot` | Python <-> C |
| `python/gait_path.py` | one foot's path over one cycle | A4 |
| `python/gait.py` | six legs, tripod/wave timing, body speed, `leg_states` | A4 |
| `python/step_cycle_plot.py` | demo 2 | plots |
| `python/gait_animation.py` | demo 3 (matplotlib, sliders) | A5 |
| `python/params.py`, `params_demo.py`, `test_params.py` | P6: parameter manager, its demo and 19 tests | A5 |
| `../laptop/behavior/maze.py`, `wall_follow.py`, `maze_demo.py` | demo 4 | A6 |
| `tools/gen_mujoco.py` | yaml -> MuJoCo XML (18 joints, position servos kp 2.0, torque cap 0.216) | A7 |
| `python/mujoco_stand.py`, `mujoco_walk.py` | stand and walk tests, viewer, GIFs, `--turn`, `--step-up`, `--m1-model` | physics results |
| `../laptop/behavior/maze_walk.py` | the maze plan walked by the physics robot | A6 |
| `python/test_*.py` | 63 tests (50 gait and physics, 13 behavior; 17 need MuJoCo) | the proof |
| `tools/audit_geometry.py` | checks the yaml against the project promises, incl. the cover table | design findings |
| `mj.sh` | runs python3 with the MuJoCo venv packages visible | running MuJoCo |
| `python/mujoco_selfright_try.py` | cancelled experiment, kept as a record | history |

## What the tests prove (and how)
- **Hand checks**: your numbers (11.6°/-25.4° and 40.9°/-46.0°).
- **Zero pose and signs**: at q = 0 the foot is at (0.056, l, -0.0854) in the leg frame.
- **Round trip**: IK then FK returns the start point (thousands of random poses on all 6 legs).
- **Oracle**: all 762 rows of M1's `ik_test_vectors.csv`: angles within 1e-6 rad; `not_allowed` rows are flagged by the limit check; `unreachable` rows must fail (750 solved, 90 not-allowed flagged, 12 unreachable).
- **MuJoCo vs C**: for 1,200 random poses the foot position in MuJoCo equals the C FK to 9 decimals. The floor force equals the robot weight within 2%. Femur torque matches weight/6 x reach within 15%.
- **Gaits**: tripod groups swing together; wave swings one leg at a time, rear to front; stance feet do not slip; all poses are inside the limits at the defaults; swing starts and ends gently; backward is the mirror of forward.
- **Behavior**: 125 random mazes: always reaches the goal, never walks through a wall, gives up instead of looping.
- **A bug the tests caught**: the first wave gait ran front to rear (a sign error in the phase offset).

---------------------------------------------------------------------------------------------------

# PART C: RESULTS AND HONEST LIMITS

## Results (geometry v1, MuJoCo, datasheet torque)
| Test | Result |
|---|---|
| Standing, six legs | height 44.5 mm (target 45), tilt 0.06°, worst servo 13% of stall |
| Standing on three legs (tripod stance) | worst femur servo 34% (reach 22.5 mm), 46% (30 mm), 62% (40 mm) |
| Tripod walk, 40 mm steps, 0.5 cycles/s | 39.7 mm/s = 0.20 L/s (99% of predicted), tilt < 0.5°, femur peak 46% of stall |
| Wave walk, 0.85 cycles/s | 0.21 L/s, femur peak 71% (was 94% before smoothing); at 1.0 cycles/s it reaches 100% |
| Backward | 96% of predicted speed, no drift |
| Turn in place, 15° per step | 14.5°/s (predicted 15°/s) |
| Climb | 20, 23 (= 0.3 H) and 26 mm steps with the body at 55 mm and 26 mm step height; a 30 mm step blocks it |
| Maze with legs (4x3) | 10 moves, 7 turns, 175 s, worst position error 32 mm (tolerance 47 mm) |

## What does NOT meet the project promises (details in GEOMETRY_REVIEW.md)
- **Crouch <= 0.6 H and the 0.8 H gap**: the lowest walking pose is 80% of H. Reaching 60% would need the femur axis at 14 mm; the yaml minimum is 30 mm.
- **Cover**: H is measured to the top of the body. The final robot has a cover, so H grows (about 95 mm if the cover hides the hip servos). The cover moves with the body, so it adds the same height standing and crouched: the ratios get worse (84-87%), and 0.3 H grows from 23 mm to 28.5 mm.
- **Step height**: max about 15 mm at the standing height (5° margin). The config was changed to match (max = default = 15 mm, 2026-12-06).
- **Short legs** (36 + 53.8 mm; the first draft had 80 + 120 mm) and **weak servos** (MG90S 0.216 N*m; the documents assumed MG996R 0.98 N*m). On paper the torque margin is fine, but real servos may deliver about half.
- **Self-righting**: cancelled for cost (stronger servos). My one experiment also failed.

## Limits of the simulation (say these before the professor does)
- The maze walls are boxes in the physics model; the maze run counts wall contacts (0 expected) and also checks dead reckoning.
- Servos are modelled as simple position servos (kp, damping, torque cap), not measured. Real servos have backlash, voltage sag and limited speed.
- Inertia is assumed about the centre of mass; friction is the yaml's rubber value; the floor is flat and rigid.
- The sensor data in the yaml (positions, ranges) are placeholders until M1 designs the mounts.
- Everything is open loop except the maze heading (simulated IMU).

---------------------------------------------------------------------------------------------------

# PART D: POSSIBLE QUESTIONS FROM A PROFESSOR (with answers)

**Q1. What exactly is your module, and what does your demo prove?**
M4 turns "walk forward with this gait" into 18 joint angles and decides where to go from sensors. The demo proves, in simulation only, that the leg math is correct (tests plus M1's 762 reference rows), that the gaits are stable and inside the joint limits, that the maze behavior reaches the goal, and that the physics robot walks at the predicted speed.

**Q2. Why inverse kinematics in closed form and not a numerical solver?**
A three-joint leg has an exact solution: the law of cosines plus atan2. It is fast (a few trigonometric calls), deterministic (no convergence problems, no initial guess), and cheap enough for the ESP32 to run for six legs every control tick. Numerical solvers are needed only for redundant or complex chains.

**Q3. Derive the IK of your leg.**
The foot plane is offset sideways by l. u = sqrt(x² + y² - l²); q1 = atan2(y, x) - atan2(l, u). In the leg plane r = u - 0.02 and h = z + 0.0316. The knee follows from the law of cosines: sin q3 = (r² + h² - Lf² - Lt²)/(2 Lf Lt). Then q2 = atan2(h, r) - atan2(-Lt cos q3, Lf + Lt sin q3).

**Q4. Why is there an `atan2(l, u)` term in the coxa angle? The textbook formula does not have it.**
The textbook assumes the foot moves in a plane through the hip axis. Here the foot plane is shifted 14.5 mm sideways. Without the correction the coxa angle is about 19° off at the standing pose. The M1 package notes the same, and the test vectors confirm it.

**Q5. Which IK solution do you choose and why? Are there singularities?**
Knee-up (q3 from `asin`), the branch this robot always uses; the other bends the leg backwards. Inside the workspace there is no singularity. At full stretch (|sin q3| = 1) the leg is straight and has no mobility in that direction. The known limitation: feet behind the hip axis (u < 0) cannot be solved; the coupled table allows about 6 mm of that, and it is documented.

**Q6. How do you know your kinematics is correct?**
Four independent checks: (1) hand-calculated values from the module documents (11.6°/-25.4°), (2) round trips, IK then FK, on thousands of random poses, (3) all 762 rows of M1's `ik_test_vectors.csv` (angles within 1e-6 rad; not-allowed and unreachable rows classified correctly), (4) the physics model's foot position equals my FK to 9 decimals for 1,200 random poses.

**Q7. How are joint limits handled?**
Coxa ±35°, femur and tibia ranges, and a coupled femur/tibia table of 8 rows, since some pairs collide. Between rows I take the intersection of both neighbours (conservative). I add a 5° margin on femur and tibia. The gait code never crashes on a bad pose: it reports a status (a red foot in the animation), and the gait should shorten the step instead.

**Q7b. How do you handle the five live parameters safely? (P6)**
A `ParameterManager` between the request and the legs. It clamps every value to the config range and says so, refuses the ripple target, and runs a limit guard that checks a whole gait cycle at every body height on the way and lowers step height, then step length, until it fits. Changes happen at safe moments: each leg takes a new step length or height at mid-stance, where the foot position does not depend on them, so no foot jumps; the gait type changes only after a stop with all six feet down. A test throws random requests at it for minutes and checks that no foot moves faster than 0.6 m/s per tick and no pose leaves the joint limits; a control test shows that changing the step length mid-cycle without the manager would jump.

**Q8. Why do you generate a C header from the yaml instead of typing the numbers?**
One source of truth. M1 owns the geometry and changes it; I never edit the yaml. When v1 replaced v0 (the femur axis moved 8.5 mm, limits changed) I replaced one file and the code followed. Only three test constants had old numbers. This removes a whole class of copy-paste errors.

**Q9. Why C17 for the motion library and Python for the rest?**
The motion library must run on an ESP32 later, so C is portable, deterministic and has no dependencies. Python with matplotlib is the fastest way to plot and animate. Python calls the same C library through `ctypes`, so the demo exercises the real code. (There is an open question with the team: the gait README says C++17, CLAUDE.md says C17.)

**Q10. Explain the tripod and wave gaits. When would you use each?**
Tripod: two groups of three legs alternate, duty 0.5, three feet always on the ground. Fast (0.20 body lengths/s here), the default for flat ground. Wave: one leg at a time, duty 5/6, five feet always down. Slower (0.12 L/s at 0.5 cycles/s), the most stable, for rough ground or when torque peaks matter.

**Q11. How is the body speed related to the gait parameters?**
speed = step_length x frequency / duty. During stance the foot moves back by one step length, and stance lasts duty/frequency seconds. Tripod: 0.04 x 0.5 / 0.5 = 40 mm/s. MuJoCo measured 39.7 mm/s (99%).

**Q12. How does the foot path work, and why is the swing eased?**
Stance: a straight line back at body speed (the foot must not slip). Swing: a curve forward and up. I ease the forward motion with `-0.5 cos(pi t)` so the speed is zero at lift-off and touchdown, and the lift is `sin^1.5`. This lowered the wave gait's servo torque peak from 94% to 71% of stall at 0.85 cycles/s. A plain sine lift broke the joint limits (a high foot while far back); a test caught it.

**Q13. Your step height is 15 mm but the config used to say 30 mm. Why? (Now the config says 15 mm too.)**
From the nominal standing height the legs reach the joint limits at about 15 mm (with the 5° margin; 19 mm with no margin). This is a design finding: the leg is short and the coupled table is tight. Options: lower the config default, raise the body (26 mm at 55 mm height), or ask M1 to extend the table. I reported it in `GEOMETRY_REVIEW.md`.

**Q14. Why simulate in MuJoCo when you already have the kinematic animation?**
The animation only shows geometry. MuJoCo adds gravity, contacts, friction, mass and servo torque limits, so it can show whether the robot really stands and walks, and how hard the servos work. It showed things kinematics cannot: speed within 1% of the prediction, no slip even at very low friction, and the torque margins.

**Q15. How trustworthy is the MuJoCo result? What is the sim-to-real gap?**
Moderately, as an early estimate. The servo model is a simple position servo (kp, damping, torque cap from the datasheet) without backlash, voltage sag or speed limits. Inertia is assumed about the centre of mass and the floor is flat and rigid. I cross-checked with two models (mine and M1's CAD model): same results. The torque margins in particular need a measurement on the printed test leg.

**Q16. The yaml warns that the femur servo is near its torque limit beyond 25-30 mm reach, but your simulation shows 46% at 30 mm. Which is right?**
Both can be consistent. My number uses the datasheet stall torque (0.216 N*m). The warning holds if real servos deliver about half (the yaml itself says real units are often weaker) or if dynamic loads add up. So the simulation shows margin on paper, not proof; a measurement on a real leg settles it.

**Q17. Explain your maze algorithm. Why does the left-hand rule work?**
In a loop-free maze (a tree) the walls form one connected curve with no islands, so following a wall visits every corridor and ends at the goal. The robot only uses three distances (front, left, right), like the ToF sensors: if the left is open turn left, else go forward, else right, else turn back. Each corridor is walked at most twice. 125 random mazes are tested.

**Q18. What if the maze has loops?**
Then the left-hand rule can circle forever around an island. The project promises loop-free mazes. The code gives up after a move limit instead of looping forever (tested). Loops would need a mapping algorithm such as Tremaux or a flood fill.

**Q19. How does the behavior connect to the legs?**
`maze_walk.py`: the plan becomes gait commands: one cell is 5 cycles of 35 mm steps (0.35 m), a turn is turning in place. A P controller on the simulated IMU yaw finishes each turn and keeps the heading. Without the feedback the heading drifted and the position error reached 177 mm (it would hit a wall); with it, 32 mm against a 47 mm tolerance. This is open loop versus feedback.

**Q20. How does the robot turn and walk backward?**
Backward = negative step length (the same path mirrored). Turning = every foot also moves on an arc around the body centre by `yaw_step * u` (a body-frame rotation, converted back to the leg frame with `hx_body_to_leg`). Turning in place is within limits up to 20° per step, but combined with 40 mm steps even 5° per step violates the limits, so curves need short steps. Measured: 14.5°/s against 15°/s predicted.

**Q21. Can it climb? What are the numbers?**
The project promises climbing 0.3 H. H is 76.6 mm naked, so 23 mm. With the body raised to 55 mm and 26 mm step height the robot got over 20, 23 and 26 mm steps (open loop); a 30 mm step blocked it. At the nominal 45 mm height it cannot (max step height 15 mm).

**Q22. What is H, and what changes when the cover is added?**
H is the floor-to-top-of-body height in the stand pose: 76.6 mm today (naked). The final robot has a cover, so H is larger (about 95 mm if the cover hides the hip servos). The cover moves with the body, so it adds the same amount when standing and crouched: the crouched height as a share of H goes from 80% to 84-87%. The crouch (<= 60%) and gap (<= 80%) promises get harder, and 0.3 H grows from 23 to 28.5 mm. The team should define H on the final covered robot.

**Q23. Which project promises are not met, and why? What do you propose?**
Crouch to 0.6 H and the 0.8 H gap (the lowest pose is 80% of H; the femur axis would need to be 14 mm, the yaml minimum is 30 mm), step height (15 mm versus 20-30 mm), and self-righting (cancelled for servo cost). Causes: short legs (36 + 53.8 mm) and weak servos. Proposals: longer legs or a lower minimum body height, an extended coupled-limit table, a measured servo torque, and a clear definition of H. All written up for M1.

**Q24. What is a coupled limit table and why do you need it?**
The femur and tibia ranges depend on each other (the links hit each other or the body at some combinations). M1's CAD analysis gives 8 rows: for each femur angle the allowed tibia interval. My code interpolates conservatively (the intersection of the two neighbouring rows). Example: femur 60° allows the tibia only between -60° and -15°.

**Q25. Why is the control at 50 Hz and the physics at 500 Hz?**
Hobby servos are driven by 50 Hz PWM (the PCA9685 runs at 50 Hz), so commands cannot change faster than 50 Hz. The physics needs a smaller time step (2 ms) for stable contact simulation.

**Q26. How would you test this on the real robot?**
First the single printed test leg (M1's G1): command IK targets and compare the foot position and servo current to the model; measure the real torque and speed. Then the full robot on a stand, then walking with the tripod gait at low speed. The calibration (pulse width at zero, direction, degrees per microsecond) belongs to M2's firmware; M4 commands joint angles in the convention of the yaml.

**Q27. What would you do next, and what is missing?**
Open items: curves with long steps, a closed-loop gait that uses IMU and ToF (obstacles, slopes), measured servo data, and agreeing with the team on H, on the step-height default and on C17 versus C++17. Self-righting is cancelled.

**Q28. How did you organize the work and use git?**
Everything is in `genel-demo/m4-demo/` on the branch `ali/m4-demo`; `main` is untouched and changes go in through a pull request. The yaml is M1's file and is never edited. Tests run on every change (`ctest` for C, `unittest` for Python). The repo has `README.md` (how to run), `STATUS.md` (done, not done, open points) and this study file.

**Q29. Did you write all of this yourself? What did the AI do?**
Be honest. I used Claude Code as an assistant under my direction: it wrote most of the code and tests, I set the goals, checked the results, made the decisions (for example cancelling self-righting, the cover question, which servo to assume), and I can explain every part. This study file and the tests exist so that I can. (Know the answers to Q2 to Q7 and Q10 to Q13 without notes.)

**Q30. What was the biggest problem you found, and what did you learn?**
The design does not meet several promises (crouch, gap, step height) and the cover makes it worse; I wrote this up with numbers for M1 instead of hiding it in the demo. Technical lessons: a ratio requirement depends on what its denominator includes; open loop drifts and feedback fixes it (the maze heading); tests catch real bugs (the wave order, the sine lift); and generating code from one source file made a design change cheap.

---------------------------------------------------------------------------------------------------

# PART E: HOW TO LEARN IT (about 5 hours)
1. Run the four demos with `DEMO_GUIDE.md` (30 min). Watch first, then read.
2. Read `src/kinematics.c` with `test/test_kinematics.cpp` beside it (45 min). Redo the IK by hand for one point.
3. Read `python/gait_path.py` and `gait.py` (45 min). Draw one tripod cycle and one wave cycle on paper (which legs are in the air at phase 0, 0.25, 0.5, 0.75).
4. Read `wall_follow.py` (`decide`) and `maze.py` (45 min). Solve a 3x3 maze by hand with the left-hand rule.
5. Read `mujoco_walk.py` (the control loop) and `maze_walk.py` (45 min).
6. Break something on purpose and read the failure: flip a sign in the IK, swap a tripod group, change the wave order, delete the `atan2(l, u)` term (40 min).
7. Read `GEOMETRY_REVIEW.md` and `STATUS.md`; be ready to explain every open point in one sentence (30 min).
8. Practice Part D out loud, in your own words (60 min).

# PART F: GLOSSARY
- **IK / FK**: inverse / forward kinematics. **DOF**: degrees of freedom (18). **Coxa, femur, tibia**: the three leg joints (hip swing, thigh, shin).
- **Stance / swing**: foot on the ground / in the air. **Duty**: fraction of the cycle in stance. **Phase**: position in the cycle (0 to 1).
- **Tripod / wave gait**: three legs at a time / one leg at a time.
- **Stall torque**: the maximum a servo can push (0.216 N*m for the MG90S). **kp**: the position servo stiffness in the model.
- **Coupled limits**: femur/tibia limits that depend on each other. **Margin**: safety distance from a limit (5°).
- **Oracle**: a trusted answer file used as the test reference. **Open loop / closed loop**: without / with feedback.
- **H**: floor to top of body in the stand pose (76.6 mm naked). **ToF**: time-of-flight distance sensor. **IMU**: inertial sensor (gives yaw and tilt).
- **Git**: a **commit** saves a snapshot in your branch; a **push** uploads it to GitHub; a **pull request** asks to merge your branch into `main`. We never touch `main` directly.
