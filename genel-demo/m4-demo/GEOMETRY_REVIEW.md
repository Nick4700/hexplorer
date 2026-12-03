# geometry.yaml v1: review from M4 (Ali), 2026-12-02

For M1. Nothing in geometry.yaml was changed. All numbers come from the v1 yaml and from M4's kinematics, checked
against two MuJoCo models (one built from the yaml, and M1's own CAD-mesh model: they give the same results).
Reproduce with `python3 tools/audit_geometry.py` and `./mj.sh python/mujoco_stand.py --sweep`.
H = floor to top of body shell in the default standing pose (proposal slide 5). Here the plate top at the 45 mm
femur-axis height gives H = 76.6 mm. If H should include the hip servo tops (+18.5 mm) it is 95.1 mm.

**What changed from v0 to v1 (this note replaces the v0 review).** Measured servo and horn: femur axis 31.6 mm below the
body origin (was 23.1), foot offset 14.5 mm (was 13.5), body 47.7 mm tall, two rows of the coupled table changed,
mass 0.812 kg. The robot now stands higher (H 76.6 instead of 68.1 mm). The main findings below did not change:
the promises on crouch, gap and step height are still out of reach.

## 1. Crouch and the gap do not fit (project promise: crouch <= 0.6 H, pass an 0.8 H gap)
| | value |
|---|---|
| 0.6 H, 0.8 H | 46.0 mm, 61.3 mm |
| Lowest walking pose in yaml (femur axis 30 mm) | plate top at 61.6 mm = 80% of H |
| Femur-axis height that 0.6 H would need | 14.4 mm (yaml minimum is 30 mm) |
| Highest ToF sensor at that pose | 102 mm above ground (they sit 40 mm above the plate) |
| Hip servo tops at that pose | 80.1 mm |
| Belly clearance (stand / lowest pose) | 37.3 mm / 22.3 mm |

With H = 95.1 mm (servo tops) the crouch limit is 57.1 mm and the plate top at 61.6 mm still misses it.
The plate alone at the lowest pose is 0.3 mm above the 0.8 H gap, and the sensors and hip servos stick far above that.
Also: with the coupled limits the legs run out of range for walking below about 40 mm femur height (see 3).

## 2. Legs are short for this body
Femur 36 mm + tibia 53.8 mm = 90 mm of leg under a 203 x 179 mm body. The first draft
(interfaces/geometry.yaml) had femur 80 mm and tibia 120 mm. In the standing pose the front feet sit 8.6 mm past
the plate edge and the rear feet 11.9 mm inside it. All six feet are shifted forward of their hip axes
(foot_lateral_offset acts the same way on every leg), so the centre of the feet is 11.7 mm ahead of the body origin.
Static stability is fine (the CoM is 38.4 mm inside the tripod triangle).
Question: is the forward shift intended?

## 3. How far a foot can lift and step (from the coupled table and limits, step length 40 mm)
| femur axis height | max step height, 5 deg margin | with 0 margin |
|---|---|---|
| 30 mm | none | none |
| 35 mm | 1 mm | 7 mm |
| 40 mm | 9 mm | 13 mm |
| 45 mm (nominal) | 15 mm | 19 mm |
| 50 mm | 20 mm | 24 mm |
| 55 mm | 26 mm | 29 mm |

Climbing 0.3 H = 23.0 mm needs a raised body (about 50 mm with zero margin, 55 mm with the margin). The yaml says
step_height_capability 20-30 mm: with the 5 deg margin that holds only from about 50 mm up, and at the nominal
45 mm it falls just short even with zero margin (19 mm). Max step length at 45 mm is about 44 mm. The config default of 30 mm step
height does not fit at the nominal height. At 30 mm femur height (the yaml's lowest pose) no 40 mm step is possible.

## 4. Servo torque
All 18 servos are MG90S: 0.216 N*m stall (datasheet, 6 V; 0.177 at 4.8 V), 4.5x less than the MG996R
(0.98 N*m) in the design documents. The documents' risk table says "stronger servos on load-bearing joints" for
climbing and self-righting. In the yaml nothing is stronger (self-righting has since been cancelled for cost). Robot weight 8.0 N. One femur servo holds
6.0 N with the foot 36 mm out. Three legs together: 18 N, so lifting the robot with one side would use
about 44% of the stall torque in the best case, before real servos (often weaker) and before dynamic loads.

MuJoCo results with v1 (datasheet torque):
| test | worst femur servo |
|---|---|
| six legs standing | 13% of stall |
| tripod stance (3 legs), reach 22.5 mm | 34% |
| tripod stance, reach 30 mm | 46% |
| tripod stance, reach 40 mm | 62% |
| tripod gait walking, 40 mm steps, 0.5 cycles/s | peak 54% |
| wave gait walking, same settings | peak 27% |

On paper there is margin, which contradicts the yaml's own warning ("near its limit beyond 25-30 mm reach"). That
warning holds only if the real servos deliver about half the datasheet torque. A measurement on a real leg would settle it.

## 5. Other differences from the design documents (known, but worth confirming)
2S battery and 2 regulators in the yaml; documents say 3S and three 20 A bucks. Mass 0.812 kg; documents say 1.8-2.2 kg.

## 6. Climbing, turning (MuJoCo, v1)
- Climbing 0.3 H = 23 mm works only with the body raised to 55 mm and 26 mm step height: the robot gets over 20, 23 and 26 mm steps; a 30 mm step blocks it. At the nominal 45 mm height it cannot (max step 16 mm with margin).
- Self-righting: cancelled by the team (servo cost). A simple open-loop push from lying on the side also never worked in 96 tries.
- Turning with 40 mm steps breaks the joint limits (even 5 deg per step); turn in place works up to 20 deg per step.
- Smoother swing lowered wave-gait torque peaks (71% of stall at 0.85 cycles/s instead of 94%).

## 7. The cover changes H (new)
This review measured the naked robot. The final robot gets a cover, so H (floor to top of the body in the stand pose) will be larger. The cover moves with the body, so it adds the same height when standing and when crouched. The promises are ratios of H, so a cover makes the crouch and gap promises harder, and the climb promise bigger in millimetres (`python3 tools/audit_geometry.py`, section 1b):

| cover top above the plate | H | 0.3 H (climb) | 0.6 H (crouch) | 0.8 H (gap) | lowest pose top (share of H) |
|---|---|---|---|---|---|
| none (naked, today) | 76.6 mm | 23.0 mm | 46.0 mm | 61.3 mm | 61.6 mm (80%) |
| hides the hip servos (18.5 mm) | 95.1 mm | 28.5 mm | 57.1 mm | 76.1 mm | 80.1 mm (84%) |
| 25 mm | 101.6 mm | 30.5 mm | 61.0 mm | 81.3 mm | 86.6 mm (85%) |
| as high as the ToF sensors (40 mm) | 116.6 mm | 35.0 mm | 70.0 mm | 93.3 mm | 101.6 mm (87%) |

- Crouch (60%) and gap (80%) are not met in any row; the covered robot is further away (84-87%).
- Climbing 0.3 H needs 28.5 mm with the smallest cover; I tested up to 26 mm (a 30 mm step blocked the robot).
- The cover needs openings for the ToF sensors (40 mm above the plate) and the camera, and it adds mass (the yaml mass is the naked robot).
- Suggestion: write down whether H is measured naked or covered, and define the promises on the final covered height.
Question 6 below asks this.

## Good news
- All 762 rows of data/ik_test_vectors.csv are reproduced by M4's C inverse kinematics (below 1e-6 rad), incl. the not_allowed and unreachable rows.
- A tripod gait walks on M1's CAD model at the speed the maths predicts (40 mm/s = 0.20 body lengths/s, target 0.15), with no slip and under 1 deg of tilt.

## Questions for M1
1. Which of the promises are being given up, or will legs/servos change? (Crouch, the gap and climbing cannot be met by the current numbers.)
2. How is H measured: plate top, or including the hip servos?
3. Is the forward foot offset intended?
4. Can the coupled femur/tibia table be extended for lower or higher poses? (The +45 and +60 deg femur rows limit the step height.)
5. Can the real servo torque be measured on the printed test leg (G1)?
6. H with the cover on: is it measured to the top of the cover, and how high is the cover (the table above)? Will the cover mass be added to the yaml?
