# 12 — Versions and updates

| Geometry version | Date | Contents |
|---|---|---|
| v1 | 2026-12-01 | **Servo and horn dimensions measured on a real MG90S; this is the geometry being printed.** The horn hub points toward the servo, so the printed links sit on the horn arms: the femur axis moves from 23.1 to **31.6 mm** below the body origin, the foot lateral offset from 13.5 to **14.5 mm**, and the body is 47.7 mm tall (was 39.3). Coupled limits: rows femur +45° (tibia max 0°) and +60° (tibia −60…−15°) changed; the rest are unchanged. Mass 0.812 kg. Same file names and conventions; regenerate and re-run `validate.py`. Sensor poses are still placeholders. |
| v0 | 2026-12-01 | First published `geometry.yaml`. Geometry, limits and masses from the CAD model (design v1c); servo values from the datasheet; sensor, IMU and camera poses are placeholders (mounts not designed). Generated: MuJoCo models (with simulated ToF, IMU, camera), URDF, C++ header, IK test vectors. |

## How updates work
- New versions keep the **same file names and structure**. Check `geometry_version` in `geometry.yaml` (and `kVersion` in the C++ header).
- Values change; conventions don't. Frames, joint signs, leg and joint order, and names are fixed. A convention change would be announced explicitly.
- When a new version arrives:
  1. Replace the whole package, or at least `geometry.yaml` together with `models/meshes/`.
  2. Run `python tools/generate_all.py`, then `python python/validate.py` (must print ALL CHECKS PASSED).
  3. Rebuild the firmware and motion library with the new header.
- Don't hand-edit `geometry.yaml` or any generated file. Ask M1 for changes so they land in the CAD-generated source. Experiments are fine in local copies.

## Expected in coming versions
- Measured geometry (G1–G3) and verified joint limits.
- Measured servo torque and speed, masses, friction.
- **Real sensor, IMU and camera poses once the mounts are designed** (status placeholder → cad).
- Real electronics sizes and positions.
