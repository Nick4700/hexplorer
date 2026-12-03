# interfaces/ — the shared contract

Agreed **before** module code depends on it (manual 12.1). Changes go through a pull request approved
by every affected module, with a version bump.

| File | Owner | Content |
|---|---|---|
| [protocol.h](protocol.h) | M2 + M5 | message definitions + version (**draft v0**) |
| [protocol.md](protocol.md) | M2 + M5 | rates, ports, field meanings, protocol rules |
| [conventions.md](conventions.md) | all | frames, legs, joints, zero pose, servo mapping |
| [geometry.yaml](geometry.yaml) | M1 | links, mounts, joint limits, masses, sensor poses (**estimates**) |
| [calibration.yaml](calibration.yaml) | M2 | per-servo channel, offset, direction (**placeholder**) |

Code, URDF and the MuJoCo model are generated from the YAML files by `tools/`, never typed by hand.
