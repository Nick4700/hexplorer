#!/bin/sh
# M2 demo: every check, using only the files in this folder. Needs g++, make, python3 with pyyaml, numpy, pytest.
#   PY=~/venvs/genel-demo/bin/python ./run_tests.sh
cd "$(dirname "$0")" || exit 1
PY="${PY:-python3}"
rc=0
echo "== C++ unit tests (781 checks)"; (cd firmware && make PYTHON="$PY" test) || rc=1
echo "== firmware core behind a stand-in bridge (UDP)"; "$PY" -m pytest -q -s -p no:cacheprovider firmware/test || rc=1
exit $rc
