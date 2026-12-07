# 05 — Servo (actuator) model

## The real servo: Tower Pro MG90S
| | Value | Status |
|---|---|---|
| Stall torque | 2.2 kgf·cm = **0.216 N·m at 6 V**; 1.8 kgf·cm = 0.177 N·m at 4.8 V | datasheet (`estimate`); **real value to be measured** on M1's single-leg test stand |
| No-load speed | 0.08 s/60° at 6 V (≈ 13.1 rad/s); 0.1 s/60° at 4.8 V | datasheet, to be measured |
| Travel | ≈ 180° | datasheet |
| Control | 50 Hz PWM from a PCA9685, pulse width sets the angle; pulse range per servo to be measured (typically ~500–2500 µs) | to be measured |
| Supply | ~6 V from the per-side regulator; **do not exceed 6.0 V** (MG90S rating; the module documentation's 6.0–6.5 V was for MG996R) | estimate |
| Feedback | **none**: the controller only knows what it commanded | fact |
| Mass | 13.4 g each (included in the link masses) | datasheet |

Horns are mounted so that each servo's travel is roughly centred on the joint's zero pose. The limits in `04` therefore sit well inside the servo travel.

## The MuJoCo model of it (`models/*.xml`, defaults class `hx`; parameters in `geometry.yaml` → `servo_model_sim`)
Each joint is driven by a MuJoCo `position` actuator, i.e. a proportional position controller like a hobby servo:

| Parameter | Value | Why |
|---|---|---|
| `kp` | 2.0 N·m/rad | The servo pushes with its full torque once it's about 6° from its target (like a stiff hobby servo). |
| `forcerange` | ±0.216 N·m | Torque saturates at stall. **This is what makes the simulation honest:** overloaded legs sag, as they would in reality. |
| joint `damping` | 0.0165 N·m·s/rad | = stall torque ÷ no-load speed, so a fully saturated servo can't move faster than ~13 rad/s (0.08 s/60°). |
| joint `armature` | 2e-4 kg·m² | Approximates the gearbox's reflected motor inertia; also keeps the simulation stable. Estimate. |
| `ctrlrange` | = joint range | Targets outside the simple limits are clipped. |

`ctrl` = the 18 joint **angle targets in radians**, in the conventions of `02`. That's exactly what M4's motion library hands to M2's hardware layer on the robot (`10`).

Not modelled: deadband (~1–2°), gear backlash, horn flex, voltage sag under load, the servo's internal speed curve, and heating at stall. If you need to tune: lower `forcerange` to the measured stall torque, and change `damping` to match the measured speed (damping = torque ÷ speed).

## Calibration on the real robot (to be measured, per servo; owned by M2 → `calibration.yaml`)
For each of the 18 servos the firmware needs:
- the pulse width at q = 0
- the direction sign
- µs per degree (or two reference points)
- the end-stop pulse widths

Then `pulse = pulse_at_zero + sign × q_deg × us_per_deg`. M2's module documentation sets each servo to the zero pose on a jig; that zero pose is the one defined in `02`. M4 never deals with pulse widths: the motion library outputs joint angles in this package's convention.
