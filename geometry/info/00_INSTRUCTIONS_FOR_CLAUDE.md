# Instructions for an AI assistant working with this package

You are helping one of the modules of **Hexplorer**, a university group project (10 people, 5 modules) building a six-legged walking robot. This package is published by **M1** (mechanical design & power). Its core is **`geometry.yaml`**, which the team's module documentation defines as M1's output and the **single source of robot geometry** for the other modules. Treat it as the hardware's specification.

## Reading order
1. `../README.md` (find your module in the table), then this file
2. `01_ROBOT_AND_ARCHITECTURE.md`: the robot and who does what
3. `02_FRAMES_AND_CONVENTIONS.md`: **read carefully; every number depends on it**
4. Your module's files (see the README table), then `11_GEOMETRY_YAML_REFERENCE.md`
5. `09_TO_BE_MEASURED.md` and `12_VERSIONS_AND_UPDATES.md`

Diagrams: `../images/frames_top_view.png`, `../images/leg_frames_side_view.png`, `../images/sensor_layout.png`, `../images/mujoco_views.png`.

## Ground rules
1. **`geometry.yaml` is the single source of truth.** Read numbers from it, or from files generated from it (`cpp/hexplorer_geometry.h`, the models). Never hand-copy constants into code. If a value looks wrong or missing, say so and ask M1; don't "fix" it locally.
2. **Generated files are never edited by hand:** `models/*.xml`, `models/hexplorer.urdf`, `cpp/hexplorer_geometry.h`, `data/ik_test_vectors.csv`. Regenerate with `python tools/generate_all.py`. That's the team's rule: models and code are generated from the YAML, not hand-built.
3. **SI units everywhere:** m, rad, kg, N·m, s. Prose sometimes gives mm or degrees and says so.
4. **Use exactly the conventions of `02`:**
   - body frame x forward, y left, z up, origin at the top-plate top centre
   - the same leg-frame definition for all legs
   - zero pose = leg straight out, femur horizontal, tibia straight down
   - q_coxa + = counter-clockwise from above, q_femur + = knee up, q_tibia + = foot outward
   - leg order FL, ML, RL, FR, MR, RR, and joint order coxa, femur, tibia
5. **Each foot is offset 14.5 mm sideways from its hip axis** (left legs −y, right legs +y in their leg frame). IK must include it; see `03`. The IK sketch in the module documentation leaves it out.
6. **Respect the coupled joint limits** (`joint_limits.coupled_femur_tibia`). They come from collision checks of the real parts. The MuJoCo model doesn't simulate the robot hitting itself, so it can't warn you.
7. **Respect the torque budget.** MG90S servos, stall about 0.216 N·m at best. Keep stance feet 20–25 mm (horizontally) from the femur axis. See `04`.
8. **The servos have no position feedback** (open loop). On the robot only commanded angles exist. Feedback is the IMU, the 7 ToF sensors, battery voltage/current, and the camera. There are no foot-contact sensors (MuJoCo has them; the robot doesn't).
9. **`estimate`, `to_be_measured` and `placeholder` values will change.** Sensor and camera poses are placeholders until the mounts are designed. Read everything at build time or run time, never bake it in.
10. Run `python python/validate.py` after any change or after receiving a new `geometry.yaml`. It must print `ALL CHECKS PASSED`.
11. The module documentation (v0.1, 7 Nov 2026) is partly outdated on hardware: it still mentions MG996R servos, a 3S battery, three row bucks, PETG, a 1.8–2.2 kg mass and self-righting. **For hardware facts, this package is current.** The module documentation's architecture (bridge, ports, who does what) still holds.

## What the provided code does
- `python/hexplorer_kinematics.py`:
  - frame transforms
  - FK
  - closed-form IK (knee-up branch, lateral offset included)
  - coupled-limit checking
  - neutral stance

  It reads `geometry.yaml`, and its IK equals the module documentation's formula plus the offset correction (`03`).
- `python/demo_mujoco.py`: a basic open-loop tripod gait in MuJoCo (about 48 mm/s, turning). It logs servo torques, foot contacts and the 7 ToF readings to CSV and plots. It's a starting point for gait tuning and the virtual robot, not a finished gait.
- `tools/`: reference generators (YAML → MJCF, URDF, C++ header, test vectors).
- `python/validate.py`: consistency checks, including a check that the ToF cones stay clear of the legs.
