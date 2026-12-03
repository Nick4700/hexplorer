# Demo guide: showing M5 (about 10 minutes)

Everything is simulation. No robot. Mehmet's original Turkish script is `DEMO_GUIDE_TR.md`; this one is for the folder `genel-demo/m5-demo/`, which runs on its own: it carries the part of M4's code it needs in `gait/` (identical copies, see `gait/README.md`). Open a terminal in `genel-demo/m5-demo/` and set:
```
PY=~/venvs/genel-demo/bin/python
```
Do the setup once, before the audience arrives.

## Setup (once)
```
PY=$PY ./run_tests.sh                   # builds M4's C kinematics (gait/), then 33 passed (about 30 s)
$PY demo/hexplorer_app.py               # opens the app window; close it again after checking it starts
(cd ../integration && $PY genel_demo.py test-contract)   # all modules agree on enums and files (optional)
```
If the native window misbehaves, add `--browser` to every `hexplorer_app.py` or `genel_demo.py` command: the same app opens in your browser.
No window at all (SSH, no display)? Use `--no-window` and open the printed `dashboard` URL yourself.
Backup: `./run_tests.sh` is itself a good demo if the screen fails.

## The story in one sentence
"M5 is the operator's side: one gateway, a live dashboard with a 3D twin, and virtual robots that speak the real protocol, so swapping in the real robot changes nothing above the gateway."

## Screen layout (30 s)
- **Top bar:** robot state (IDLE, ARMED, WALKING, STOPPED), link, battery; red **STOP** on the right.
- **Left panel:** Control (Arm, Remote / Autonomous, drive pad, Stand / Crouch / Sit) and Gait (Tripod / Wave and four sliders).
- **Middle:** the 3D twin and the camera.
- **Bottom:** five plots and the **Link** card (telemetry Hz, command Hz, latency, twin Hz, command source, recording).

## Demo 1: walking, twin and plots, P1 + P2 (2 min)
Run: `$PY demo/hexplorer_app.py`  (the kinematic robot with M4's gait and C inverse kinematics from `gait/`)
1. Press **Arm**. The robot stands in the zero pose (the shared definition of H).
2. Hold **W**. State becomes **WALKING**; the twin walks a tripod gait.
3. Point at the Link card: telemetry about 50 Hz, command 20 Hz, `3D twin 25 Hz` (promise: 5 Hz or more).
4. Go through the five plots: joint angles, foot paths (the side view shows the half-ellipse of the swing), gait phase (a bar = foot on the ground), roll and pitch, voltage and current.
Say: "The 18 angles come from M4's real C inverse kinematics; the twin is M1's URDF, generated from `geometry.yaml`."

## Demo 2: live parameters, P3 (1.5 min)
1. Press **Wave**: in the gait-phase plot the legs now lift one at a time, rear to front.
2. Move **Step length**, **Speed**, **Body height**: the twin and plots change.
3. Push **Step height** up to 40 mm: a yellow note appears ("the robot makes the steps smaller"). Say: "The robot, not the dashboard, refuses what the legs cannot do (protocol rule 5). It checks the whole gait cycle with M4's IK, lowers the step and reports it." Put it back to 20 mm.
Say: "The config default is 30 mm, too high for the v1 legs; the app starts at 20 mm. That is a finding for M4 and M2."

## Demo 3: modes, STOP and safety, P4 (2.5 min)
Close the app. Run: `$PY demo/hexplorer_app.py --auto` (starts the stand-in behavior program).
1. Arm, then press **Autonomous**: the drive pad locks, the Link card shows command source `behavior`, and the robot walks by itself and turns at the wall (the real behavior is M4's).
2. Press **STOP** (or Space): state turns **STOPPED** at once, red band. Say: "A stop passes from any source in any mode and does not wait for the next 20 Hz tick. The test measures it under 0.2 s."
3. **Clear stop**, then **Arm**. Switch back to **Remote**.
4. If you have a gamepad: left stick drives, A = arm, B = stop, Y = mode.
5. Watchdog: say "if the bridge dies, the robot stops itself within 1 s" and point at the test `test_watchdog_stops_robot_when_bridge_dies`.

## Demo 4: video, P5 (30 s)
Under the camera, the page prints `320x240 ✓ · 15 fps ✓ · delay ~5 ms ✓`: the page measures it itself. The stream is a test source in the real ESP32-CAM format; the real camera URL is `http://hexcam.local:81/stream`.

## Demo 5: recording and replay (1 min)
The Link card shows "Recording ● N packets". Close the app, then run `$PY demo/hexplorer_app.py --robot replay`: the last session plays back instead of a robot. Say: "this is how we debug without a robot."

## Demo 6: the same dashboard on other robots, P6 (2 min)
These need the other module folders next to this one, so run them from `genel-demo/integration/`: `cd ../integration`.
- **Physics:** `$PY genel_demo.py --robot mujoco` (M4's gait in MuJoCo: gravity, friction, torque limits). Arm, hold W. Say: "roll, pitch and the upside-down flag now come from physics, not from a formula."
- **Firmware core:** `$PY genel_demo.py --robot firmware` runs M2's real robot-side C++ code (compiled for the PC, fake hardware) behind the same UDP. The dashboard does not notice.
- **With perception:** add `--m3` to the MuJoCo command and M3's `perception` messages flow through the bridge.
Say: "Real robot later: `--robot none --robot-host hexplorer.local`. Nothing above the bridge changes."

## Tests to quote (30 s)
`./run_tests.sh`: 33 tests. The best ones:
- `protocol.h` is compiled with a real C++ compiler and every field offset is compared with the Python side (rule 9).
- The leg order is compared with `conventions.md` and `calibration.yaml`.
- M4's copy of `geometry.yaml` equals M1's, byte for byte.
- Stop under 0.2 s; watchdog under 1 s; the limit guard keeps every pose inside the joint limits.

## Questions you may get
- **Why an app and not a website?** The code is web technology (three.js, uPlot); the window is the operating system's own web engine (pywebview). The same code runs on Windows, Mac and Linux.
- **Why does the twin show commanded angles?** The servos are open loop, no angle feedback. The documents promise exactly this.
- **Why does the step shorten when I turn?** At 40 mm the legs hit their limits in a curve. The robot shortens step and turn together; it is normal and silent.
- **Is the twin smooth at 25 Hz?** The page slides between two reports (about 40 ms behind) and only shows poses the robot reported.
- **What if a packet is lost?** Every command carries the full state; the next one repairs it. One-shot actions have a counter, so a stop repeated for 10 packets runs once.
- **What if git and the documents disagree?** Git wins. Example: the document says MG996R and 3S, git says MG90S and 2S. The contradictions inside git are listed under "Open points" in `README.md`.
- **Is the maze connected?** Not yet. The physics robot is behind the protocol, but M4's maze loop is still its own script.
- **Is it real hardware?** No. Simulation only, as the plan says for this demo.
