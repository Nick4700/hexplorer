# 06 — Mass properties

In `geometry.yaml` → `links` (per link: `mass`, `com`, `inertia_full`, `parts_g`, `frame`), plus `mass_total`, `mass_assumptions` and `mass_status`. The MuJoCo models and the URDF take their `<inertial>` values from here. Status: **estimate**; the real masses are to be measured by weighing (`09`).

| Link (per leg unless noted) | Mass | Centre of mass (link frame, mm) | Contents |
|---|---|---|---|
| torso (whole body) | 519 g | (0.5, 0, −13.7) | 2 body plates, 6 hip mounts, 6 hip servos, battery, PDB, 2 regulators, 2 PCA9685, ESP32, ESP32-CAM, 70 g wiring/screws/sensors |
| coxa (L) | 23.4 g | (13.2, −5.1, −29.1) | coxa link + femur servo |
| femur (L) | 4.5 g | (18.2, 20.1, 0) | femur plate |
| tibia (L) | 21.0 g | (0, −6.3, 1.0) | tibia + tibia servo + foot |
| **Total robot** | **≈ 812 g** | | |

- **Right legs** mirror the left: the y of the CoM flips sign, and so do the products of inertia ixy and iyz. Both sides are listed explicitly (`coxa_L`, `coxa_R`, …).
- **Link frames** sit on each link's joint, with axes parallel to the leg frame at zero pose (`02`). The coxa frame is on the hip axis at body z = 0. The torso uses the body frame.
- **Inertia** is about the CoM, in kg·m², as ixx, iyy, izz, ixy, ixz, iyz.

How these were made:
- **Printed parts:** CAD volume × PLA 1.24 g/cm³, corrected for 3 perimeters + 20% infill. Inertia assumes uniform density inside each part.
- **Servos:** 13.4 g each, as uniform boxes.
- **Electronics:** catalogue/estimated masses, placed where they sit in the CAD (`electronics` in the YAML; status placeholder).
- Servo horns and screws (~1–2 g per joint) are not included.

The torso is 64% of the mass, so its total mass and CoM height matter most for stability. Small leg-mass errors hardly matter.
