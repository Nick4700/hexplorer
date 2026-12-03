# genel-demo: one demo folder per module

No robot exists yet, so each module is shown alone, in simulation. Every `mN-demo/` folder
- mirrors the layout of the main repo (`firmware/`, `gait/`, `laptop/...`, `dashboard/`, `sim/`, `interfaces/`, `config/`),
  so it can later be copied onto the repo root;
- carries its own copy of the shared files it needs (`interfaces/`, `config/`, `geometry`), so it **runs and tests on its own**;
- has `run_tests.sh`, `STUDY.md` / `STUDY_TR.md` (notes and professor questions) and `DEMO_GUIDE.md` (the demo script)
  (M1 has `README.md` and `DEMO_GUIDE.md`; M2 has only the README so far).

| Folder | Module | Runs alone with | Demo |
|---|---|---|---|
| `m1-demo/` | M1 mechanical: geometry package, models, ESP32 zero-pose sketch | `./run_tests.sh` | `DEMO_GUIDE.md` |
| `m2-demo/` | M2 firmware core + ESP32 layer | `./run_tests.sh` (stand-in bridge) | `README.md` |
| `m3-demo/` | M3 perception + ESP32 demos | `./run_tests.sh` | `DEMO_GUIDE.md` |
| `m4-demo/` | M4 gait, kinematics, behavior, MuJoCo | `./run_tests.sh` | `DEMO_GUIDE.md` (run from `gait/`) |
| `m5-demo/` | M5 bridge, dashboard, virtual robots | `./run_tests.sh` (carries the M4 code it needs in `gait/`) | `DEMO_GUIDE.md` |
| `integration/` | all of them together | `python genel_demo.py ...` | `README.md` |

Setup once: see `integration/README.md` (a Python venv; `PY=~/venvs/genel-demo/bin/python`).
Before the demo: `./preflight.sh` (`--full` adds the physics tests). It must end with `ALL OK: ready for the demo`.
Suggested order: M4 (legs, gait) then M3 (perception) then M5 (dashboard, ties it together) with `integration`'s `--robot mujoco --m3`.

## Rules of this folder
- `interfaces/`, `config/`, `geometry/` inside the modules are **read-only copies** (from `main`, and M1's published geometry).
  `integration/tests/test_contract.py` fails if one of them differs from the others. Never edit them by hand.
- M5's code is Mehmet's PR #1, M3's `laptop/`, `firmware/`, `tools/` is Ahmet's PR #2: moved into the repo layout, logic unchanged.
- Generated files (`firmware/src/generated/`, `build/`) are not committed; the module's `run_tests.sh` makes them.

## Merging later
Because every module folder has the repo's own shape, merging should mostly be a copy: `cp -r mN-demo/. <repo>/` for each module in turn.
The identical shared copies merge without conflict; `demo/` folders hold only demo helpers and can be left out. Open points: where M1's
`geometry/` package lives in the repo (the repo has only `interfaces/geometry.yaml`), and M4's python files that sit under `gait/python/`.
