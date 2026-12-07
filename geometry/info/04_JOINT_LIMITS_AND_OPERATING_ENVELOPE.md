# 04 — Joint limits and operating envelope

## Simple limits (also the MuJoCo joint ranges)
| Joint | Min | Max | Status / note |
|---|---|---|---|
| coxa | −35° | +35° | cad. Checked for collisions with the body and neighbouring legs at ±35°; larger swings not verified. |
| femur | −45° | +60° | cad |
| tibia | −60° | +50° | cad. Envelope only; the real range depends on the femur angle (next table). |

## Coupled femur / tibia limits (use these!)
Collision-free tibia range at each femur angle, found by collision-checking the real CAD parts with the leg mounted on the body, at coxa −35°, 0° and +35°, in 5° steps:

| q_femur | q_tibia min | q_tibia max |
|---|---|---|
| −45° | −45° | +50° |
| −30° | −55° | +50° |
| −15° | −60° | +50° |
| 0° | −55° | +45° |
| +15° | −55° | +40° |
| +30° | −55° | +40° |
| +45° | −55° | 0° |
| +60° | −60° | −15° |

- Between rows use the **intersection** of the two neighbouring rows (that's what `Hexapod.tibia_range_for()` does).
- Above femur +60° nothing was verified; treat it as not allowed.
- Keep about **5° margin** from these limits in planned motion (the parts and assembly have tolerances).
- Machine-readable: `geometry.yaml` → `joint_limits.coupled_femur_tibia.table` (radians, plus a `deg` field). In C++: `kCoupled[]` and `coupledTibiaRange()` in `cpp/hexplorer_geometry.h`, which suits M2's clamping and M4's motion library.
- **MuJoCo does not enforce this table.** The model doesn't simulate contact between the robot's own parts, so check poses in code.

What the limits mean physically: a very negative tibia folds the foot in under the body and hits the bottom plate. A high femur combined with an outward tibia hits the body's top plate.

## Operating envelope (torque-driven)
The MG90S is a small servo. The **femur servo** is the bottleneck, because it carries the body weight times the foot's horizontal distance from the femur axis (the "reach").

| | Value | Status |
|---|---|---|
| Nominal femur-axis height above ground | 45 mm (body origin at 76.6 mm) | estimate |
| Body height range | femur axis 30–55 mm (`crouch` uses 32, `tall` 55) | estimate |
| Nominal stance reach (foot ↔ femur axis, horizontal) | 22.5 mm | estimate |
| Keep reach in stance | **20–25 mm**; avoid > 30 mm | estimate |
| Step height capability | 20–30 mm | estimate |
| Body underside below body origin | 47.7 mm (ground clearance = height of origin − 47.7 mm) | cad |
| Ground clearance | crouch ≈ 16 mm, stand ≈ 29 mm, tall ≈ 39 mm | cad / estimate |
| Coxa swing for walking | stay within ±35° | cad |

Torque budget (robot ≈ 0.8 kg, servo stall 0.216 N·m at 6 V):
- Standing on six legs, reach 22.5 mm: about **0.028 N·m per femur servo (13% of stall)**. MuJoCo and hand calculation agree.
- Tripod walking (three legs carry the robot), from `demo_mujoco.py`: peaks of about **0.10 N·m (46%)**.
- Worst case (only two legs carrying, plus dynamic loads ×1.5) at reach 20–25 mm: about **56–68% of stall** at 0.75 kg (M1's analysis). At reach 36 mm (zero pose) it's about 97%, so **never stand in the zero pose**.
- Real servos often reach less than the datasheet torque. The real value is to be measured (`09`). Plan for 60–70% of stall at most in normal operation.

## Gait-relevant notes
- Tripod groups: **A = FL, MR, RL** and **B = FR, ML, RR**.
- At default parameters the tripod demo uses a stance foot travel of 24 mm, a 1.0 s cycle and a 15 mm lift. That gives about 48 mm/s, with coxa angles well inside ±35°.
- Wave or ripple gaits keep more legs on the ground. That lowers torque per leg and is useful on uneven ground and stairs.
- Climbing steps: lift high (femur up, tibia folded in). The top rows of the coupled table are what limit this.
