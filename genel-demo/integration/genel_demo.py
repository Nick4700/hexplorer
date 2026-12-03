"""Combined demo: starts M5's app on top of the other modules' demo folders, and runs the cross-module tests.

Each module folder (m1-demo ... m5-demo) runs and tests ALONE (see its README and run_tests.sh). This launcher is the
only place that puts them together, the way the merged repo will.

    python genel_demo.py                       # app window: kinematic robot (M4 gait + C IK), test camera
    python genel_demo.py --robot mujoco        # MuJoCo physics robot behind the same UDP protocol
    python genel_demo.py --robot fake          # without M4 code
    python genel_demo.py --robot firmware      # M2's firmware core as the robot (UDP server, fake hardware)
    python genel_demo.py --robot replay        # play back the newest recording
    python genel_demo.py --robot mujoco --m3   # + M3 perception program (topic `perception`)
    python genel_demo.py --auto                # + the stand-in behavior program (autonomous mode)
    python genel_demo.py --browser             # a browser tab instead of the app window (also --no-window)

    python genel_demo.py test-contract         # M1..M5 use the same enums, leg order, slots, files (fast)
    python genel_demo.py test-mujoco           # the physics robot behind M5's bridge (real time, about 30 s)
    python genel_demo.py test-m3-bridge        # M3 on M5's real bridge and M4's robot
    python genel_demo.py test-m2-bridge        # M2's firmware behind M5's real bridge
    python genel_demo.py test-m1 | test-m2 | test-m3 | test-m4 | test-m5    # one module alone (its run_tests.sh)

Layout (every module folder mirrors the main repo and can be copied onto the repo root):
    genel-demo/
        m1-demo/  geometry/ interfaces/ demo/                     M1: geometry package, models, generators
        m2-demo/  firmware/ tools/ interfaces/ config/ geometry/  M2: firmware core, ESP32 layer, tests
        m3-demo/  firmware/ laptop/ tools/ config/ demo/          M3: perception (Ahmet's PR #2) + ESP32 demos
        m4-demo/  gait/ laptop/behavior/ config/                  M4: gait, kinematics, behavior, MuJoCo
        m5-demo/  laptop/bridge/ dashboard/ sim/ demo/            M5: bridge, dashboard, virtual robots
        integration/                                              this launcher, the MuJoCo robot, cross-module tests
"""
import os
import runpy
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
GENEL = HERE.parent
M2_FW = GENEL / "m2-demo" / "firmware"
M3 = GENEL / "m3-demo"
M4_GAIT = GENEL / "m4-demo" / "gait"
M5 = GENEL / "m5-demo"

os.environ.setdefault("HEX_M4_DIR", str(M4_GAIT))

PYTEST = [sys.executable, "-m", "pytest", "-s", "-p", "no:cacheprovider"]


def run_module_tests(n, extra):
    env = dict(os.environ, PY=sys.executable)
    script = GENEL / ("m%d-demo" % n) / "run_tests.sh"
    sys.exit(subprocess.call(["sh", str(script), *extra], env=env))


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else ""
    extra = sys.argv[2:]
    if cmd in ("test-m1", "test-m2", "test-m3", "test-m4", "test-m5"):
        run_module_tests(int(cmd[-1]), extra)
    if cmd == "test":                                   # kept from before: M5's own tests
        run_module_tests(5, extra)
    if cmd == "test-contract":
        sys.exit(subprocess.call([*PYTEST, "tests/test_contract.py", *extra], cwd=HERE))
    if cmd == "test-mujoco":
        sys.exit(subprocess.call([*PYTEST, "tests/test_mujoco_robot.py", *extra], cwd=HERE))
    if cmd == "test-m3-bridge":
        sys.exit(subprocess.call([*PYTEST, "tests/test_m3_on_m5_bridge.py", *extra], cwd=HERE))
    if cmd == "test-m2-bridge":
        sys.exit(subprocess.call([*PYTEST, "tests/test_m2_behind_m5_bridge.py", *extra], cwd=HERE))

    if "--robot" in sys.argv and sys.argv[sys.argv.index("--robot") + 1:][:1] == ["firmware"]:
        # M2's real firmware core (comms, state machine, safety, servo output) serves UDP 4210/4211; the app sees it as a
        # real robot (--robot none). Fake hardware stands in for the boards.
        import atexit
        if subprocess.call(["make", "-s", "PYTHON=" + sys.executable, "build/m2_sim"], cwd=M2_FW) != 0:
            sys.exit("m2_sim did not build (g++ needed)")
        sim = subprocess.Popen([str(M2_FW / "build" / "m2_sim")])
        atexit.register(sim.kill)
        i = sys.argv.index("--robot")
        sys.argv[i + 1:i + 2] = ["none", "--robot-host", "127.0.0.1"]
    if "--m3" in sys.argv:
        # M3's perception program starts with the app: reads telemetry, publishes `perception`
        sys.argv.remove("--m3")
        sys.path.insert(0, str(M3 / "demo"))
        import asyncio
        import threading
        import m3_bridge
        threading.Thread(target=lambda: asyncio.run(m3_bridge.run("ws://127.0.0.1:8765")), daemon=True).start()
    for p in (M5 / "laptop" / "bridge", M5 / "laptop" / "common", M5 / "sim"):
        sys.path.insert(0, str(p))
    sys.path.insert(0, str(HERE))
    if "--robot" in sys.argv and sys.argv[sys.argv.index("--robot") + 1:][:1] == ["mujoco"]:
        # M5's app does not know 'mujoco'; the physics robot takes the kinematic robot's place (m5-demo does not change)
        import mujoco_robot
        mujoco_robot.install()
        sys.argv[sys.argv.index("--robot") + 1] = "kinematic"
    sys.argv[0] = str(M5 / "demo" / "hexplorer_app.py")
    runpy.run_path(sys.argv[0], run_name="__main__")


if __name__ == "__main__":
    main()
