"""Hexplorer M5 desktop application: bridge + virtual robot + test camera + dashboard in one window.

    python hexplorer_app.py                      # kinematic robot (M4's gait), test camera, app window
    python hexplorer_app.py --robot fake         # synthetic robot, no M4 code needed
    python hexplorer_app.py --robot replay       # play back the newest recording as the robot
    python hexplorer_app.py --robot none --robot-host hexplorer.local --cam http://hexcam.local:81/stream
                                                 # the real robot: only the bridge and the dashboard run
    python hexplorer_app.py --auto               # also start the stand-in behavior program (cmd_auto)
    python hexplorer_app.py --browser            # open in the default browser instead of an app window

Runs the same on Windows, macOS and Linux: Python + the operating system's own web view (pywebview: WebView2 on
Windows, WebKit on macOS, GTK/Qt WebKit on Linux). If no web view is available it opens the browser instead.
The parts are the same programs that can run on their own (bridge.py, sim/*.py); they still talk over the real
UDP ports and the WebSocket, so the dashboard cannot tell a virtual robot from the real one.
"""
import argparse
import math
import asyncio
import sys
import threading
import time
import webbrowser
from pathlib import Path

HERE = Path(__file__).resolve().parent
M5 = HERE.parent
for _p in (M5 / "laptop" / "bridge", M5 / "laptop" / "common", M5 / "sim"):
    sys.path.insert(0, str(_p))

import bridge as bridge_mod  # noqa: E402
import hexproto as hp  # noqa: E402


def pick_robot(kind):
    """Kinematic needs M4's code and its C library; build it if missing, fall back to fake if impossible."""
    if kind != "kinematic":
        return kind
    import virtual_robot as vr
    m4 = vr.find_m4_dir()
    if m4 is None:
        print("app: M4's m4-demo folder not found (HEX_M4_DIR); using the fake robot")
        return "fake"
    if not (m4 / "build" / "libhexplorer_motion.so").exists():
        try:
            import setup_m4
            setup_m4.build(m4, quiet=True)
            print("app: built M4's kinematics library")
        except (SystemExit, Exception) as e:  # noqa: BLE001
            print(f"app: cannot build M4's library ({e}); using the fake robot")
            return "fake"
    return "kinematic"


def start_step_height(bridge, robot):
    """Start with a step height the legs can do. config/gait_params.yaml's default (30 mm) is more than the v1 legs
    can lift at the standing height (M4 STATUS, open point in README), so the demo would warn from the first step.
    The value is computed from geometry.yaml with M4's IK (both gaits, default step length, 5 deg margin), rounded
    down to 5 mm; the slider range stays the config range."""
    cfg = hp.gait_param_config()["step_height"]
    safe = robot.motion.safe_step_height(bridge.cmd["step_length"], robot.h_zero)
    safe = max(cfg["min"], math.floor(safe * 200 + 1e-9) / 200)
    if safe < bridge.cmd["step_height"]:
        print(f"app: step height starts at {safe * 1000:.0f} mm (config default {cfg['default'] * 1000:.0f} mm "
              f"is more than the legs can lift at the standing height)")
        bridge.set_params({"step_height": safe})


def start_backend(a, ready):
    """Run every asyncio part in one background thread; the GUI needs the main thread."""
    async def main():
        net = hp.network_config()
        rec_dir = None if a.no_record else hp.REPO / "data" / "recordings"
        robot_host = a.robot_host or "127.0.0.1"
        b, _, _, btask = await bridge_mod.start(robot_host, net["command_port"], net["telemetry_port"],
                                                a.ws_port, "127.0.0.1", rec_dir)
        tasks = [btask]
        info = {"robot": a.robot}
        if a.robot in ("fake", "kinematic"):
            import virtual_robot as vr
            robot, _, rtask = await vr.serve(a.robot, host="127.0.0.1", port=net["command_port"],
                                             battery_start=a.battery_start, battery_drain=a.battery_drain)
            tasks.append(rtask)
            if a.robot == "kinematic":
                start_step_height(b, robot)
        elif a.robot == "replay":
            import replay
            path = replay.newest_recording() if not a.replay_file else Path(a.replay_file)
            if path is None:
                info["robot"] = "replay (no recording yet)"
            else:
                packets = replay.load(path)
                # the bridge is recording too: do not record the replay into a new file that replays itself
                tasks.append(asyncio.create_task(replay.play(packets, loop_forever=True,
                                                             cmd_port=net["command_port"])))
                info["robot"] = f"replay of {path.name}"
        if a.auto:
            import auto_stub
            tasks.append(asyncio.create_task(auto_stub.run(f"ws://127.0.0.1:{a.ws_port}")))
        info["recording"] = b.rec.path
        ready.update(info)
        ready["event"].set()
        try:
            await asyncio.gather(*tasks)
        finally:
            b.rec.close()

    threading.Thread(target=lambda: asyncio.run(main()), daemon=True).start()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", choices=["kinematic", "fake", "replay", "none"], default="kinematic")
    ap.add_argument("--robot-host", help="address of the real robot (with --robot none)")
    ap.add_argument("--replay-file")
    ap.add_argument("--cam", help="MJPEG stream URL (default: built-in test stream)")
    ap.add_argument("--auto", action="store_true", help="start the stand-in behavior program")
    ap.add_argument("--browser", action="store_true", help="use the default browser instead of an app window")
    ap.add_argument("--no-window", action="store_true", help="only start the servers (open the URL yourself)")
    ap.add_argument("--no-record", action="store_true")
    ap.add_argument("--ws-port", type=int, default=8765)
    ap.add_argument("--http-port", type=int, default=8000)
    ap.add_argument("--battery-start", type=float)
    ap.add_argument("--battery-drain", type=float, default=1.0)
    a = ap.parse_args()
    if a.robot == "replay":
        a.no_record = True
    a.robot = pick_robot(a.robot)

    cam = a.cam
    if not cam:
        import test_cam
        test_cam.start(8081)
        cam = "http://127.0.0.1:8081/stream"
    bridge_mod.start_http(a.http_port)
    ready = {"event": threading.Event()}
    start_backend(a, ready)
    if not ready["event"].wait(10):
        raise SystemExit("app: backend did not start (is another copy running? ports 4210/4211/8765/8000)")
    url = (f"http://127.0.0.1:{a.http_port}/dashboard/index.html"
           f"?ws=ws://127.0.0.1:{a.ws_port}&cam={cam}")
    print(f"app: robot = {ready['robot']}; bridge ws://127.0.0.1:{a.ws_port}; camera {cam}")
    if ready.get("recording"):
        print(f"app: recording to {ready['recording']}")
    print(f"app: dashboard {url}")

    if a.no_window:
        pass
    elif not a.browser:
        try:
            import webview
            webview.create_window("Hexplorer · M5 Dashboard", url, width=1500, height=920, min_size=(1000, 650))
            webview.start()
            return
        except Exception as e:  # noqa: BLE001  (no GUI backend on this machine)
            print(f"app: no app window available ({e}); opening the browser")
            webbrowser.open(url)
    else:
        webbrowser.open(url)
    try:
        while True:
            time.sleep(3600)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()