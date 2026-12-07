# 11 — `geometry.yaml` reference

Units: m, rad, kg, N·m, s. Many leaf values are `{value, status, note}`. Read `value`; `status` is `design`, `cad`, `estimate`, `to_be_measured` or `placeholder`. Load with any YAML 1.1 parser (e.g. PyYAML `safe_load`). I²C addresses are written as hex integers (`0x30`).

| Key | Contents | Main users |
|---|---|---|
| `robot`, `geometry_version`, `date`, `source` | identification; check `geometry_version` at build time | all |
| `units`, `status_legend` | unit and status definitions | all |
| `frames.body`, `frames.leg` | text definitions of the body and leg frames (`02`) | all |
| `legs.<FL…RR>` | `hip_xy` [m], `yaw` [rad] (+`yaw_deg`), `side`, `foot_lateral_offset` [m] | M4, M5 |
| `leg_order`, `tripod_groups` | `[FL, ML, RL, FR, MR, RR]`; A = FL, MR, RL; B = FR, ML, RR | M4, M2, M5 |
| `leg_chain` | axis/zero-pose text; `femur_axis_offset_x`, `femur_axis_offset_z`, `femur_length`, `tibia_length`, `foot_lateral_offset_abs`, `foot_radius`, `coxa_joint_height` | M4, M5 |
| `joint_limits.coxa/femur/tibia` | `min`, `max` [rad] (+`deg`) | M2, M4, M5 |
| `joint_limits.coupled_femur_tibia.table[]` | rows `{q_femur, q_tibia_min, q_tibia_max, deg}`; intersect neighbouring rows in between | M2, M4 |
| `operating_envelope` | nominal femur-axis height, height range, stance reach, max reach for torque, step height, body underside | M4 |
| `servo` | MG90S: `supply_voltage`, `stall_torque`, `no_load_speed`, `travel`, `pulse_width_range_us`, calibration note, driver | M2, M4, M5 |
| `servo_model_sim` | MuJoCo actuator parameters: `kp`, `damping`, `armature` | M5 |
| `contact.friction` | MuJoCo friction triple (sliding, torsional, rolling) | M5 |
| `body` | plate thicknesses and heights, extents, `length_x`, `width_y`, standing footprint (feet spans, max foot radius) | M3, M4, maze sizing |
| `links.<name>` | `mass`, `com`, `inertia_full` (ixx, iyy, izz, ixy, ixz, iyz about the CoM), `parts_g`, `frame`; names `torso`, `coxa_L/R`, `femur_L/R`, `tibia_L/R` | M5 (models), M4 (dynamics) |
| `mass_total`, `mass_assumptions`, `mass_status` | ≈ 0.812 kg, how it was estimated | all |
| `sensors.imu` | model, `i2c_addr`, `pos`, `rpy` | M3, M2 |
| `sensors.tof` | model, `fov_full_deg`, `range_m`, `side_pair_baseline_m`, `units[]` = `{slot, name, i2c_addr, pos, dir}` | M3, M2 |
| `sensors.camera` | `pos`, `dir`, `up`, `fovy_deg`, `min_resolution` | M3, M5 |
| `materials` | name → RGBA | M5 |
| `visual.<link>` | list of `{mesh, material}`; mesh paths relative to `models/` | M5 |
| `electronics` | placeholder boxes `{name, size, center, mass, material}` in the body frame | M5 (visuals), M1 |
| `collision` | torso hull mesh; foot sphere and shin capsule given in the tibia frame (`"foot_lateral_offset"` = substitute the leg's value); `self_collision: false` | M5 |

Link frames: the `torso` uses the body frame. Every leg link's frame sits on its joint (coxa: hip axis at z = 0; femur: femur axis; tibia: knee axis), with axes parallel to the leg frame at zero pose. Meshes in `models/meshes/` are in exactly these frames, in metres.
