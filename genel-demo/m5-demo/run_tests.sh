#!/bin/sh
# M5 demo: every check, using only the files in this folder. Needs python3 with: websockets numpy pyyaml pillow pytest
# (requirements.txt), g++ (protocol.h is compiled for the C/Python check) and a C compiler for M4's kinematics (gait/).
#   PY=~/venvs/genel-demo/bin/python ./run_tests.sh
cd "$(dirname "$0")" || exit 1
PY="${PY:-python3}"
"$PY" demo/setup_m4.py || exit 1
exec "$PY" -m pytest -p no:cacheprovider "$@"
