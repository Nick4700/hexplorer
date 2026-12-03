#!/bin/sh
# Demo preflight: every module on its own, then the modules together. One line per result.
#   ./preflight.sh          quick (about 2 minutes)
#   ./preflight.sh --full   also the real-time MuJoCo robot tests (about 1 more minute)
# Uses the demo's Python (default ~/venvs/genel-demo, change with GENEL_VENV=...).
cd "$(dirname "$0")" || exit 1
PY="${GENEL_VENV:-$HOME/venvs/genel-demo}/bin/python"
[ -x "$PY" ] || { echo "preflight: no python at $PY (see README.md, setup)"; exit 1; }
export PY
fail=0
run() {  # run <label> <command...>
    label="$1"; shift
    if out=$("$@" 2>&1); then printf 'ok    %s\n' "$label"; else printf 'FAIL  %s\n' "$label"; echo "$out" | tail -8; fail=1; fi
}
echo "-- each module alone"
for m in 1 2 3 4 5; do run "m$m-demo ./run_tests.sh" sh "m$m-demo/run_tests.sh"; done
echo "-- modules together"
run "contract (M1-M5 agree, copies identical)" "$PY" integration/genel_demo.py test-contract
run "M3 on M5's real bridge"                   "$PY" integration/genel_demo.py test-m3-bridge
run "M2 firmware behind M5's real bridge"      "$PY" integration/genel_demo.py test-m2-bridge
[ "$1" = "--full" ] && run "MuJoCo robot behind the bridge" "$PY" integration/genel_demo.py test-mujoco
mkdir -p m3-demo/demo/samples
run "M3 demo inputs"  "$PY" m3-demo/tools/perception/generate_test_inputs.py --out-dir m3-demo/demo/samples
[ $fail -eq 0 ] && echo "ALL OK: ready for the demo" || echo "SOMETHING FAILED: see above"
exit $fail
