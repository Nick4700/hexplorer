#!/bin/sh
# M3 demo: every check, using only the files in this folder. Needs: python3 with numpy, opencv-contrib-python, pyyaml,
# websockets, pytest (see ../README.md), and g++ for the C++ orientation test.
#   PY=~/venvs/genel-demo/bin/python ./run_tests.sh
cd "$(dirname "$0")" || exit 1
PY="${PY:-python3}"
rc=0
echo "== C++ orientation test and tool"
mkdir -p build demo/samples && g++ -std=c++17 -Wall -Wextra -Werror -pedantic firmware/test/estimation/orientation_test.cpp -o demo/samples/orientation_test \
    && demo/samples/orientation_test || rc=1
# Ahmet's C++/Python parity test looks for exactly this file and SKIPS silently when it is missing
g++ -std=c++17 -Wall -Wextra -Werror -pedantic tools/perception/orientation_cli.cpp -o build/orientation_cli.exe || rc=1
echo "== M3 own tests (laptop/tests/perception), parity test included"; "$PY" -W ignore -m unittest discover -s laptop/tests/perception || rc=1
echo "== demo tests (sketches, chain, wall meter, Mega bench, stand-in bridge)"
"$PY" -m pytest -q -p no:cacheprovider demo/tests || rc=1
exit $rc
