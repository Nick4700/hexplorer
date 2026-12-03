#!/bin/sh
# M4 demo: every check, using only the files in this folder.
# Needs: cmake + a C/C++ compiler (GoogleTest is fetched or found by CMake), python3 with numpy, pyyaml, matplotlib,
# and MuJoCo in a virtual environment (gait/mj.sh, default ~/venvs/mujoco, or MUJOCO_VENV=...).
cd "$(dirname "$0")" || exit 1
rc=0
echo "== C library: build + tests";  cmake -S gait -B gait/build >/dev/null && cmake --build gait/build >/dev/null && ctest --test-dir gait/build || rc=1
echo "== gait + physics tests (gait/python)";  gait/mj.sh -m unittest discover -s python || rc=1
echo "== behavior tests (laptop/behavior)";    gait/mj.sh -m unittest discover -s ../laptop/behavior || rc=1
exit $rc
