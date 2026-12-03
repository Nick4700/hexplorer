#!/bin/sh
# Run python3 with MuJoCo available, from any terminal, without exporting anything.
# Usage:  ./mj.sh <python arguments>        e.g.  ./mj.sh -m mujoco.viewer --mjcf=build/hexplorer.xml
# MuJoCo lives in a virtual environment (default ~/venvs/mujoco, change with MUJOCO_VENV=...).
VENV="${MUJOCO_VENV:-$HOME/venvs/mujoco}"
SP=$(echo "$VENV"/lib/python3*/site-packages)
if [ ! -d "$SP" ]; then
    echo "mj.sh: cannot find MuJoCo packages in $VENV (set MUJOCO_VENV to your venv folder)" >&2
    exit 1
fi
cd "$(dirname "$0")" || exit 1
PYTHONPATH="$SP${PYTHONPATH:+:$PYTHONPATH}" exec python3 "$@"
