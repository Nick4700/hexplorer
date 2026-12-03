#!/bin/sh
# M1 demo: every check, using only the files in this folder. Needs python3 with numpy, pyyaml, pytest and g++
# (the zero-pose sketch is compiled and run on the PC against a fake Arduino core).
#   PY=~/venvs/genel-demo/bin/python ./run_tests.sh
cd "$(dirname "$0")" || exit 1
PY="${PY:-python3}"
rc=0
echo "== geometry.yaml self-checks (validate.py)";                  "$PY" geometry/python/validate.py | tail -2 || rc=1
echo "== generated files (URDF, MuJoCo, C++ header, IK vectors) match geometry.yaml"; "$PY" geometry/tools/generate_all.py --check || rc=1
echo "== zero-pose table is up to date";                            "$PY" tools/gen_zero_pose.py --check || rc=1
echo "== zero-pose sketch (compiled and run against a fake Arduino core)"; "$PY" -m pytest -q -p no:cacheprovider demo/tests || rc=1
exit $rc
