# Hexplorer geometry package (M1) — `geometry.yaml` and everything generated from it

**From:** M1 (mechanical & power) · **For:** M2 (firmware), M3 (perception), M4 (gait, kinematics & behaviour), M5 (simulation & dashboard)
**Geometry version:** v1 · **Date:** 2026-12-01

This is M1's published geometry: **`geometry.yaml`**, the single source of robot geometry that the module documentation asks M1 to provide. Alongside it are the files generated from it:
- the MuJoCo models
- the URDF for the 3D twin
- a C++ header for the firmware and motion library
- IK test vectors

There's also reference Python code and the generators themselves, so every module can check its own code against the same numbers.

Every value in `geometry.yaml` is labelled `design`, `cad`, `estimate`, `to_be_measured` or `placeholder`. The sensor and camera mounts are not designed yet, so their poses are placeholders. Everything still to be measured is listed in `info/09_TO_BE_MEASURED.md`.

## Quick start
```bash
pip install -r python/requirements.txt                 # numpy, pyyaml, mujoco, matplotlib
python python/validate.py                              # must end with ALL CHECKS PASSED
python -m mujoco.viewer --mjcf=models/hexplorer.xml    # look at the robot (Simulation -> Key: stand / crouch / tall)
python python/demo_mujoco.py                           # tripod walk driven by the reference IK
```

## Where to start, per module
| Module | Read | Use |
|---|---|---|
| **M2** firmware & safety | `info/02`, `04`, `05`, `10` | `cpp/hexplorer_geometry.h`: joint limits for clamping, coupled-limit helper, I²C addresses, sensor slots |
| **M3** perception | `info/02`, `08`, `10` | `geometry.yaml` → `sensors` (ToF slots, poses, cones, side-pair baseline, IMU, camera); simulated ToF rangefinders and camera in the MuJoCo model |
| **M4** gait, kinematics & behaviour | `info/02`, `03`, `04`, `05` | `cpp/hexplorer_geometry.h`, `data/ik_test_vectors.csv` (for GoogleTest), `python/hexplorer_kinematics.py` (reference IK) |
| **M5** simulation & dashboard | `info/07`, `10`, `11` | `models/hexplorer.urdf` (three.js twin), `models/hexplorer.xml` (MuJoCo robot), `tools/` (reference generators for your `tools/`) |

Everyone: `info/00_INSTRUCTIONS_FOR_CLAUDE.md` (ground rules), `info/01_ROBOT_AND_ARCHITECTURE.md`.

## Contents
| Path | What it is |
|---|---|
| `geometry.yaml` | **The single source.** Frames, legs, link lengths, joint limits (including the coupled femur/tibia table), masses and inertias, servo model, operating envelope, body dimensions, sensor/camera/IMU poses, visual and collision shapes. Reference: `info/11_GEOMETRY_YAML_REFERENCE.md`. |
| `models/hexplorer.xml` | MuJoCo robot with CAD meshes, 18 servo actuators, IMU, 7 simulated ToF rangefinders, camera, foot contacts, keyframes. **Generated.** |
| `models/hexplorer_simple.xml` | Same physics with simple shapes, single file. **Generated.** |
| `models/hexplorer.urdf` | URDF for the three.js twin (urdf-loader) and other tools. **Generated.** |
| `models/meshes/` | STL meshes in **metres** (MuJoCo/URDF units), one per part and side, in each link's frame. **Not for printing**: Cura reads them as mm, so they appear 1000× too small and in the wrong orientation. Print files come from M1. |
| `cpp/hexplorer_geometry.h` | Header-only constexpr geometry for the ESP32 (C++17). **Generated.** |
| `data/ik_test_vectors.csv` | 762 IK cases (expected joint angles, allowed or not, unreachable) for unit tests. **Generated.** |
| `tools/` | The generators (`generate_all.py`, `gen_mjcf.py`, `gen_urdf.py`, `gen_cpp_header.py`, `gen_test_vectors.py`). They read only `geometry.yaml`. |
| `python/` | Reference kinematics, MuJoCo demo, `validate.py`. |
| `cad/` | STEP parts and the assembled robot (STEP + GLB), in mm. |
| `images/` | Frame diagrams, sensor layout, MuJoCo screenshots. |

## Uploading to a Claude Project
Upload `README.md`, `geometry.yaml`, `info/`, `python/`, `tools/`, `cpp/`, the three files in `models/` (not `meshes/`) and `images/`. Keep `models/meshes/`, `cad/` and `data/` in the shared repository.

## Contact
Geometry questions or change requests: M1. Don't hand-edit `geometry.yaml` or the generated files; new versions keep the same names (see `info/12_VERSIONS_AND_UPDATES.md`).
