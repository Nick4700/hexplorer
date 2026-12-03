# gait/ in m5-demo: the part of M4 that M5 uses

M5's kinematic robot calls M4's gait generator and C inverse kinematics. These files are **byte-identical copies** from
`../../m4-demo/gait/` (checked by `integration/tests/test_contract.py`), so M5 runs alone with the real M4 code.
Not copied: M4's tests, plots, MuJoCo scripts, CMake (see m4-demo for them). Build the library once with
`python demo/setup_m4.py` (`run_tests.sh` does it); it only needs a C compiler. Do not edit these files here.
