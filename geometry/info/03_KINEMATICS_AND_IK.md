# 03 — Kinematics and IK

Reference implementation: `python/hexplorer_kinematics.py` (class `Hexapod`, reads `geometry.yaml`). C++ constants: `cpp/hexplorer_geometry.h`. Test data for the C++ motion library: `data/ik_test_vectors.csv`.

| Symbol | YAML key | Meaning | Value | Status |
|---|---|---|---|---|
| `c` (L_c) | `leg_chain.femur_axis_offset_x` | hip axis → femur axis, horizontal along the leg | 0.020 m | design |
| `h_f` | `leg_chain.femur_axis_offset_z` | femur axis height relative to body z = 0 | −0.0316 m | cad |
| `L1` (L_f) | `leg_chain.femur_length` | femur axis → knee axis | 0.036 m | design |
| `L2` (L_t) | `leg_chain.tibia_length` | knee axis → foot tip | 0.0538 m | cad |
| `e` | `legs.<leg>.foot_lateral_offset` | foot plane offset along leg-frame y | −0.0145 left / +0.0145 right | cad |
| `r_f` | `leg_chain.foot_radius` | foot ball radius | 0.0055 m | design |

## Forward kinematics (one leg, leg frame)
```
d = c + L1*cos(qf) + L2*sin(qf + qt)          # horizontal distance hip axis -> foot, along the swung leg
z = h_f + L1*sin(qf) - L2*cos(qf + qt)
x_leg = cos(qc)*d - sin(qc)*e
y_leg = sin(qc)*d + cos(qc)*e
```
To the body frame: `p_body = hip_xy + Rz(yaw) * (x_leg, y_leg)`; z is unchanged.

## Inverse kinematics (one leg)
Given a foot-tip target in the **body frame**:
1. To the leg frame: `(x, y, z) = Rz(-yaw) * (p_body - hip_xy)`.
2. **Coxa, with the lateral offset:** `u = sqrt(x² + y² − e²)` and `qc = atan2(y, x) − atan2(e, u)`.
3. **Planar part, relative to the femur axis:** `r = u − c`, `Z = z − h_f`, `D² = r² + Z²`. It's reachable if `|L1 − L2| < D < L1 + L2`.
4. `sin qt = (D² − L1² − L2²) / (2·L1·L2)`, so `qt = asin(...)`. This is the knee-up branch, the one this robot always uses.
5. `qf = atan2(Z, r) − atan2(−L2·cos qt, L1 + L2·sin qt)`.
6. Check the coupled limits (`04`; `pose_allowed()` in Python, `coupledTibiaRange()` in C++).

**Note for M4.** Steps 3–5 are exactly the formula in the module documentation (§8 of M4), with `r` measured from the femur axis and `Z` relative to the femur-axis height. The **only difference is step 2.** The documentation uses `q1 = atan2(y, x)` and `r = sqrt(x² + y²) − L_c`, which assumes the foot moves in a plane through the hip axis. On this robot the foot plane is offset by `e = ±14.5 mm`, so use `u` instead of `sqrt(x² + y²)` and subtract `atan2(e, u)` from q1. Without it, the coxa is off by about 19° at the neutral stance, and by ~30° or more with the feet tucked in. With it, the documentation's formula reproduces every test vector (checked).

There's no iteration and no singularity inside the usable workspace. It's cheap enough for every control tick on the ESP32.

## Test vectors (`data/ik_test_vectors.csv`)
- **Columns:** `leg, x, y, z, q_coxa, q_femur, q_tibia, status`. The foot target is in the body frame, in metres; angles are in radians.
- **Status:** `ok` (inside the coupled limits), `not_allowed` (reachable, but outside the coupled limits), `unreachable` (the IK must report failure; the angles are `nan`).
- **What a correct implementation does:** reproduces q to < 1e-6 rad for every `ok` and `not_allowed` row, and flags every `not_allowed` and `unreachable` row.
- 762 rows covering all six legs. They're regenerated with the geometry, so they always match `geometry.yaml`.

## Body pose → foot targets
To move or tilt the body with the feet planted (crouch, leveling, lean):
1. Keep each planted foot fixed in a ground frame.
2. For the desired body pose `(R, t)`, the foot target in the body frame is `p_body = Rᵀ (p_ground − t)`.
3. Run the leg IK on it.

Crouching by 13 mm = every foot target 13 mm higher in the body frame.

## Neutral stance
`neutral_foot(leg, body_height, reach)`:
- `body_height` = femur-axis height above the ground (`operating_envelope.nominal_femur_axis_height`, 0.045)
- `reach` = horizontal foot distance from the femur axis (`nominal_stance_reach`, 0.0225)
- the foot sits in its offset plane, with q_coxa = 0

Result: q = (0, +11.6°, −25.4°) on every leg, and the body origin is 76.6 mm above the ground.

## Workspace notes
- Geometric reach from the femur axis is up to L1 + L2 = 89.8 mm. Torque and the coupled limits make the useful region much smaller (`04`).
- From the default stance a foot can lift about 20–30 mm (the step capability).
- IK raises or returns failure for unreachable or disallowed targets. Gait code should shorten the step, not crash.

## Validation
FK(IK(p)) = p to machine precision. The MuJoCo foot sites and the URDF chain agree with this FK to under 1 µm (`python/validate.py`). FK at zero pose reproduces the CAD foot tip (56.0, −14.5, −85.4) mm for a left leg.
