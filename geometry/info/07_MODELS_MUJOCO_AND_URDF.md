# 07 — Generated models: MuJoCo and URDF (mainly for M5)

![MuJoCo views](../images/mujoco_views.png)

All model files are **generated from `geometry.yaml`** by `tools/` (`python tools/generate_all.py`). `python/validate.py` checks they're up to date. The generators read nothing but the YAML, so they're a working reference for M5's own `tools/` code generation: reuse them, or check your output against theirs.

## `models/hexplorer.urdf` (3D twin, ROS tools)
- **Links:** `torso`, then per leg `<leg>_coxa` → `<leg>_femur` → `<leg>_tibia` → `<leg>_foot` (a massless frame at the foot tip).
- **Joints:** revolute `<leg>_coxa|femur|tibia`, with the same names, axes, limits (lower/upper, effort = stall torque, velocity = no-load speed) and zero pose as `02`. So joint angles from telemetry can be applied by name with no conversion. The foot link hangs on a fixed joint, `<leg>_foot_fixed`.
- **Visuals:** CAD meshes, `meshes/*.stl` relative to the URDF (keep the URDF next to `models/meshes/`). The electronics are box visuals with names, and materials carry colours.
- **Collision:** a convex hull for the torso; a foot sphere and a shin cylinder per leg.
- **three.js:** `urdf-loader` with the STL loader works directly. Set `robot.joints['FL_femur'].setJointValue(q)` from the commanded angles. For the body attitude, rotate the root by the telemetry roll and pitch.
- The URDF contains a `<mujoco>` block (ignored by other tools) so MuJoCo can load it too. `validate.py` uses that to check its kinematics against the reference.

## `models/hexplorer.xml` (MuJoCo virtual robot) and `models/hexplorer_simple.xml`
- **Opening it:** `python -m mujoco.viewer --mjcf=models/hexplorer.xml`, or drag the file into MuJoCo's `simulate` app (keep `meshes/` next to it). `hexplorer_simple.xml` is a single self-contained file with simple shapes and identical physics.
- **Keyframes:** `stand` (femur axes 45 mm above the ground), `crouch` (32 mm), `tall` (55 mm). Each sets the pose and the servo targets.
- **Structure:**
  - `torso` with a free joint `root`, then 6 × (`<leg>_coxa` → `<leg>_femur` → `<leg>_tibia`)
  - timestep 2 ms, `implicitfast` integrator
- **Actuators:** 18 `position` servos named like the joints. `ctrl` = joint angle targets in rad. The servo model is in `05`.
- **Sensors:**
  - `imu_acc` and `imu_gyro` at the `imu` site
  - `torso_quat`, `torso_pos`
  - `<leg>_<joint>_torque`: actual servo torque, for plots
  - `<leg>_contact`: foot contact, simulation only
  - `tof<slot>_<name>`: **7 ToF rangefinders** along each sensor's viewing direction, cut off at 1.2 m, −1 = no hit
- **Camera:** `esp32cam` at the camera pose (fovy 50°, an estimate). Render it offscreen for perception tests (`MUJOCO_GL=egl` on headless machines).
- **Contacts:** robot shapes have `contype=2 conaffinity=1` and the world keeps MuJoCo's defaults, so **the robot collides with the world but not with itself.** Self-collision is handled by the joint limits (`04`). Collision shapes are group 3 (hidden by default); visual meshes are group 2.
- **Friction:** 0.8 (rubber foot caps assumed; to be measured).
- **Adding a maze or steps:** add geoms to `<worldbody>` with default contact settings, e.g. a 25 mm step: `<geom type="box" size="0.15 0.3 0.0125" pos="0.25 0 0.0125"/>`. For a maze, keep the robot file as is and build a scene file that `<include>`s it, so a new geometry version drops in.

## Validated behaviour
- Foot sites and the URDF chain match the Python FK to under 1 µm.
- All keyframes stand stably (about 1 mm servo sag, femur torque 0.028 N·m).
- The tripod demo walks at about 48 mm/s with peak femur torque about 0.10 N·m (46% of stall).
- All 7 ToF cones stay clear of the legs in stance, walking swing, crouch, tall and high-step poses.

## Known simplifications
- **Servo:** torque-limited P-controller (no deadband, backlash or voltage sag).
- **Masses and limits:** estimates and CAD values.
- **Sensors:** each simulated ToF is a single ray, while the real VL53L0X has a 25° cone and reports roughly the nearest strong return within it. The camera's lens is an estimate.
- **No self-collision.** Flat floor unless you add terrain.
