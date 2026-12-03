# Study notes: M5 simulation, bridge and dashboard (detailed)

Turkish version: `STUDY_TR.md`. Demo script: `DEMO_GUIDE.md` (and Mehmet's original `DEMO_GUIDE_TR.md`). Code overview: `README.md`.

How to use this file: Part A explains the ideas, Part B walks through the code file by file, Part C is the results and
the honest limits, Part D is a list of questions a professor could ask, with answers, Part E is a learning plan and
Part F a glossary. Read A to C once, then practice D out loud. The numbers were measured on this computer with the
code in `genel-demo/`; re-run the commands in `DEMO_GUIDE.md` to check them.

The M5 code in this folder is Mehmet's PR #1, copied unchanged (the only edit: `numpy` added to `requirements.txt`).
These study files are documentation only. The physics robot (`../integration/mujoco_robot.py`) and the cross-module tests
(`../tests/`) were added around it by M4's side and do not change M5's code.

---------------------------------------------------------------------------------------------------

# PART A: THE IDEAS

## A1. What M5 is and what the demo proves
M5 is the **operator's side** of the Hexplorer hexapod: everything on the laptop that talks to the robot and shows
what it does. Because no robot exists, M5 also provides **virtual robots** that speak the real protocol. The six promises:

| Promise | Meaning | Where |
|---|---|---|
| P1 | 3D twin at 5 Hz or more, all 18 joint angles | `dashboard/twin.js` |
| P2 | At least 5 live plots | `dashboard/app.js`, `index.html` |
| P3 | The five gait parameters, live | `bridge.py` `set_params`, sliders |
| P4 | Gamepad or GUI control; remote and autonomous modes; a stop that always works | `bridge.py` arbitration, `app.js` |
| P5 | Video at least 320 x 240, 10 fps or more, delay under 1 s | `dashboard/video.js` |
| P6 | A MuJoCo robot and a maze loop | `../integration/mujoco_robot.py` (physics robot); the maze loop is still M4's own script |

The demo proves, in simulation only, that the whole operator chain works end to end: dashboard, bridge, protocol, robot. And that you can swap the virtual robot for the real one later without changing anything above the bridge.

## A2. The architecture in one picture
```
                        WebSocket JSON, port 8765                 UDP, ports 4210 (commands, 20 Hz) and 4211 (telemetry, 50 Hz)
 dashboard / programs  <------------------------->   BRIDGE   <------------------------------------------------>   robot
 (browser window)        topics: telemetry, status,   (only gateway)                                      (virtual: kinematic, MuJoCo, M2 firmware core;
                         cmd_remote, cmd_auto,                                                              later: the real ESP32)
                         params, mode, perception
 camera:  ESP32-CAM  --HTTP MJPEG, port 81-->  dashboard video panel (the page measures size, fps and delay)
```
Rules that follow from this picture:
- **Only the bridge talks UDP to the robot.** The dashboard and the behavior programs (M3, M4) talk to the bridge over WebSocket. So a virtual robot and a real robot look identical to everything above the bridge.
- The robot is always the **truth**: the dashboard shows what the robot reports (telemetry), never what was sent.

## A3. The protocol (shared with M2)
Three fixed binary messages (`interfaces/protocol.h`, mirrored in `hexproto.py`): **Command** (laptop to robot), **Telemetry** (robot to laptop), **Calibration** (one servo to a raw angle, only while idle). Little-endian, packed, no strings, every message starts with a header: magic `0x4858` ("HX"), version, type, sequence number.

The nine rules (`interfaces/protocol.md`) you should know:
1. **Send state, not events.** Every command carries the full desired state, at 20 Hz. A lost packet is repaired by the next.
2. **One-shot actions use a counter** (stand, sit, crouch, stop...). The robot runs an action when the counter changes; a repeated packet never runs it twice and a lost one cannot make it vanish (the next carries the same counter).
3. **Every packet has a version**; mismatches are dropped.
4. **Fixed layout**; new fields are only appended.
5. **The robot validates everything and clamps** values.
6. **The watchdog belongs to the robot**: no valid command within 0.5 s means a safe stop, in every mode.
7. **The robot reports, the laptop displays.**
8. **Only the bridge arbitrates** which source is active; a stop always passes.
9. **C and Python definitions are checked against each other by a test.** `laptop/tests/bridge/test_protocol.py` compiles a small C++ program that includes `protocol.h` and compares the size and every field offset with the Python mirror.

Enums on the wire: gait (tripod, wave, ripple = target), action (none, stand, sit, crouch, self_right, stop, climb), robot state (boot, idle, armed, active, fault, estop), feature bits (leveling, auto self-right, ToF reflex). Leg order on the wire is **L1 R1 L2 R2 L3 R3**; the geometry yaml names the same legs FL FR ML MR RL RR in another order, so `hexproto.py` maps between them in one place. The shared parts are checked together in `../integration/tests/test_contract.py`.

## A4. The bridge (`bridge.py`)
One `asyncio` program with one UDP socket and one WebSocket server.
- **Sends** the full command state at a fixed 20 Hz.
- **Arbitration.** The dashboard mode is `remote` or `autonomous`. In remote mode the motion (forward, sideways, turn) comes from the topic `cmd_remote`; in autonomous mode from `cmd_auto`. A source silent for more than 0.5 s counts as "no motion" (a crashed behavior program must not leave the robot walking). When the mode changes, the new source starts from "no motion" until it speaks.
- **Stop always passes.** A `stop` action or an `estop` topic from any source, in any mode, clears all motion and is sent immediately, not at the next tick.
- **Parameters** (the five: gait, step height, step length, speed, body height) are clamped to the ranges in `config/gait_params.yaml`.
- **Telemetry** is decoded, enriched (state name, fault names, invalid ToF as null) and sent to the browser at 25 Hz (every second packet); `status` reports link state, rates, latency, source and recording.
- **Relay** of `perception` (from M3) to the dashboard and the behavior programs.
- **Recording.** Every UDP packet in and out is stored with a timestamp in `data/recordings/session-*.jsonl`. `sim/replay.py` plays a recording back as a fake robot, so you can debug without a robot.
- **HTTP** server (port 8000, localhost only) for the dashboard files and the URDF.

## A5. The virtual robots
All of them play **M2's side** of the protocol, using one shared class, `VirtualRobot` (`sim/virtual_robot.py`):
- **Validation**: size, magic, version, type, finite numbers, valid enums; bad packets are dropped. (Checking old or repeated sequence numbers is done by M2's firmware core, not by this class.)
- **Clamping** to the config ranges.
- **Action counter**: an action runs when the counter changes. `stop` puts the robot in the `estop` state; `stand`, `sit` and `crouch` change the stance; `self_right` (cancelled) and `climb` (proposed) are ignored here.
- **State machine**: boot, idle, armed, active; fault; estop. Arming goes idle to armed; motion makes it active; with no motion for 1 s it returns to armed. A disarm clears an e-stop.
- **Watchdog**: no valid command for 0.5 s sets the `comm_lost` fault and stops.
- **Battery model** (voltage falls with time and load; thresholds from `config/battery.yaml`) and **ToF rays** cast into a walled arena (1.6 x 1.2 m with one block) using the real sensor poses from M1's yaml.

They differ only in where the 18 joint angles come from:
| Robot | Angles from | Physics | Use |
|---|---|---|---|
| `fake` | a simple made-up motion | none | no M4 code needed |
| `kinematic` | M4's gait generator and C inverse kinematics | none | the default |
| `mujoco` (`../integration/mujoco_robot.py`) | M4's gait as targets; MuJoCo servos follow them | gravity, friction, torque limit | roll, pitch, yaw and the upside-down flag come from the physics |
| `firmware` (`../m2-demo/firmware`) | M2's real firmware core compiled for the PC (UDP server, fake hardware) | none | the robot-side C++ code behind the same UDP |
| `replay` | a recorded session | none | debugging without a robot |

**The limit guard** (protocol rule 5: the robot clamps what it cannot do). Before a request is used, the kinematic robot checks a whole gait cycle with M4's IK and limit check. If the legs cannot do it: first the step height is lowered (this is reported as the `limited` fault bit and shown as a yellow note), then step length and turn are shortened together (normal, silent). So the robot never sends a pose outside the joint limits, whatever the dashboard asks. Changes in step, turn and heights are rate-limited, so a key press or a slider jump never makes a leg jump.

## A6. The dashboard (`dashboard/`)
A web page (three.js, urdf-loader, uPlot), shown in a native window (pywebview), or in the browser.
- **Top bar:** robot state, link, battery, a big red **STOP** (Space).
- **Control:** Arm, Remote / Autonomous, drive pad (W A S D or arrows; or a gamepad: left stick drives, A = arm, B = stop, Y = mode), Stand, Crouch, Sit.
- **Gait:** Tripod / Wave and the sliders for step height, step length, speed and body height, with ranges from `config/gait_params.yaml`.
- **3D twin:** M1's URDF (generated from `geometry.yaml`, with the real meshes), posed by the 18 **commanded** angles, plus roll, pitch, yaw, the body height implied by the feet, and the seven ToF rays from the yaml sensor poses.
- **Camera panel:** the page itself measures resolution, frames per second and delay of the MJPEG stream.
- **Five plots:** joint angles, foot paths (top and side), gait phase (a bar for every foot on the ground), roll and pitch, voltage and current.
- **Link card:** telemetry Hz, command Hz, latency, twin Hz, command source, recording.

The twin shows **commanded** angles because the servos are open loop (no angle feedback): that is a deliberate promise in the documents. A fault flag seen for one packet is held on screen for a moment so it does not blink at 50 Hz.

## A7. Where the numbers come from
"Git is the source of truth." Nothing about the robot is typed into M5's code: leg order from `conventions.md`, geometry from `geometry.yaml` (M1 v1), the URDF generated from it, ports and watchdog from `config/network.yaml`, parameter ranges from `config/gait_params.yaml`. A test (`laptop/tests/bridge/test_sources.py`) scans the code for hand-typed geometry. Where git contradicts itself, M5 uses the file as it is and lists the contradiction under "open points".

## A8. How the other modules plug in
- **M4:** the kinematic robot calls M4's `gait.py` and the C IK; the physics robot drives MuJoCo with M4's gait. The real behavior program (maze, wall following) will connect as a normal WebSocket program sending `cmd_auto`. Today `auto_stub.py` stands in: walk forward, turn left when a front ToF reads under 0.25 m.
- **M3:** `../m3-demo/demo/m3_bridge.py` reads `telemetry` and publishes `perception` back through the bridge.
- **M2:** `--robot firmware` runs M2's firmware core in place of the virtual robot; on the real robot only the address changes (`--robot none --robot-host hexplorer.local`).

---------------------------------------------------------------------------------------------------

# PART B: THE CODE, FILE BY FILE

| File | What it does | Read it for |
|---|---|---|
| `laptop/common/hexproto.py` | Python mirror of `protocol.h`: field layouts, pack, unpack, validate, leg mapping | A3 |
| `laptop/bridge/bridge.py` | UDP + WebSocket + HTTP, arbitration, recording (about 350 lines) | A4 |
| `sim/virtual_robot.py` | `VirtualRobot` (validation, state machine, watchdog, battery, ToF), `FakeMotion`, `KinematicMotion` with the limit guard, `Arena` | A5 |
| `sim/replay.py` | plays a recording as a fake robot | recording |
| `sim/test_cam.py` | MJPEG test stream in the ESP32-CAM format, with a timestamp in every frame | video |
| `demo/auto_stub.py` | stand-in behavior program | A8 |
| `demo/hexplorer_app.py` | starts everything and opens the native window | running it |
| `demo/setup_m4.py` | builds M4's C library on any OS | running it |
| `dashboard/index.html`, `app.js` | the page: state, controls, plots, keyboard, gamepad | A6 |
| `dashboard/twin.js` | the 3D twin (URDF + roll/pitch/yaw + ToF rays) | A6 |
| `dashboard/video.js` | MJPEG panel with size, fps and delay measurement | P5 |
| `laptop/tests/bridge/test_protocol.py` | C against Python: sizes, offsets, constants, round trips, bad packets | rule 9 |
| `laptop/tests/bridge/test_sources.py` | M4's yaml equals M1's; URDF current; leg order; no hand-typed geometry | A7 |
| `laptop/tests/bridge/test_system.py` | end-to-end: real bridge, real UDP, virtual robots | the proof |
| `../integration/mujoco_robot.py`, `../integration/tests/test_mujoco_robot.py` | physics robot behind the same UDP, and its 5 tests | A5 |
| `../integration/tests/test_contract.py` | M1 to M5 use the same enums, leg order, slots | A3 |

## What the tests prove (33 in `m5-demo/tests/`)
- **Protocol**: sizes and every field offset match a real C++ compile of `protocol.h`; constants and enums match; messages round-trip; random, short, long and NaN packets are dropped.
- **Sources**: M4's `geometry.yaml` equals M1's byte for byte; the URDF is current (M1's own generator with `--check`); every wire joint exists in the URDF; the standing height is the zero pose; the wire leg order follows `conventions.md` and `calibration.yaml`; no geometry numbers are typed in M5's code.
- **System** (a real bridge and robot in one process, over real UDP and WebSocket): rates (telemetry about 50 Hz, command about 20 Hz) and config; arbitration by mode; a silent source means no motion; **stop passes from every source and mode, reaches the robot in under 0.2 s and runs once** even when repeated in 10 packets; parameters are clamped; the watchdog stops a walking robot within 1 s when the bridge dies; the kinematic robot equals M4's IK; legs move when walking; **the limit guard keeps every pose inside the joint limits**; walking, turning, reversing and stopping never make a leg jump; calibration is accepted only while idle; recording and replay.

---------------------------------------------------------------------------------------------------

# PART C: RESULTS AND HONEST LIMITS

## Results (measured on this computer)
| Item | Result |
|---|---|
| M5 tests | 33 / 33 pass (`./run_tests.sh`, alone; M4's gait code it uses is copied in `gait/`) |
| Physics robot tests | 5 / 5 pass, real time |
| Walking, tripod, command 40 mm/s, step height 20 mm | physics 40.1 mm/s, M4's math 40.0; roll and pitch under 0.2 degrees; busiest servo at 31% of stall torque |
| Dashboard in a headless browser | state WALKING, twin 26 Hz (promise 5 Hz or more), 5 plots live, camera 15 fps, no console errors |
| Autonomous mode (`auto_stub`, 85 s, physics robot) | command source `auto`; it came within 214 mm of a wall and turned (yaw 0 to 111 degrees); no collision; tilt 0.2 degrees |
| Link | telemetry about 50 Hz, command 20 Hz, watchdog 0.5 s, stop under 0.2 s |

## What is not proven, or open
1. **No real robot, camera or gamepad.** Everything ran against virtual robots. The native window and the gamepad were not tried on a real screen in the session that measured these numbers (it had no display).
2. **P6 is partly met.** The MuJoCo robot runs behind the UDP protocol, but the maze loop (M4's `maze_walk.py`) is not behind it yet, and the arena has one block, not a maze. `auto_stub` only says "turn at a wall". Next step: M4's wall-following logic as a real `cmd_auto` program and a maze arena.
3. **Servo current is made up.** `current` comes from M5's simple model (depends on speed), not from servo torque.
4. **Commanded, not measured.** The twin and plots show commanded angles. Real servos have no feedback, so this is by design, but it will not show a stalled servo.
5. **Open points in git** (listed in `README.md`): battery 3S in `config/battery.yaml` against a 2S pack in `geometry.yaml`; default step height 30 mm is too high for the v1 legs (the app starts at 20 mm and says so); **H has two definitions** (M5: zero pose, 85.4 mm; M4: 76.6 mm, `body_height = -9 mm` gives M4's stance); fault bits 7 to 10 exist in M2's firmware but not in `hexproto.py` or `protocol.h` yet (the dashboard would show them as bare numbers).
6. **Security.** The WebSocket and the HTTP server listen only on localhost; there is no login. UDP is plain. That is fine for a demo on one computer, not for a robot on a shared Wi-Fi.
7. **Limit guard lives only in the virtual robot.** M2's firmware needs the same guard (or the same table) before real servos move.

## Limits of the simulation (say these before the professor does)
- The kinematic robot has no physics: it cannot fall, slip or stall. The physics robot has only the walls of the arena.
- The camera is a test stream with a timestamp, in the real ESP32-CAM format; the real camera is M2's.
- Wi-Fi delay and packet loss are not simulated (UDP on localhost).

---------------------------------------------------------------------------------------------------

# PART D: POSSIBLE QUESTIONS FROM A PROFESSOR (with answers)

**Q1. What exactly is your module, and what does your demo prove?**
M5 is the operator side: the bridge, the dashboard with a 3D twin and five plots, recording and replay, and virtual robots that speak the real protocol. The demo proves that the whole chain works end to end, in simulation, and that the virtual robot can be replaced by the real one without changing anything above the bridge.

**Q2. Why a bridge in the middle? Why not let the dashboard talk to the robot?**
One gateway means one place for the rules: it decides which source controls the robot, makes sure a stop always passes, records everything and keeps the robot's UDP format away from the browser. Every other program (perception, behavior, dashboard) only needs WebSocket and JSON.

**Q3. Why UDP between bridge and robot?**
Commands are sent 20 times a second as full state, so a lost packet costs 50 ms and the next one repairs it. A TCP connection would resend old commands late, which is worse for control than losing them. The robot watchdog covers a total loss of link.

**Q4. What does "send state, not events" mean?**
Every command contains everything the robot should do now (mode, motion, five parameters, action). The robot does not need to remember a sequence of events. One-shot actions like "stand" use a counter, so a repeated packet does not repeat the action and a lost packet does not lose it.

**Q5. What happens if the link breaks? If the laptop program crashes?**
If the bridge stops sending, the robot's watchdog (0.5 s) triggers a stable stop, in every mode. If a behavior program crashes, its motion is "stale" after 0.5 s and the bridge sends zero motion. A test kills the bridge while the robot walks and checks that the robot stops within 1 s, the project promise.

**Q6. How do you make sure STOP always works?**
A stop from any source, in any mode, clears all motion and is sent immediately, bypassing the 20 Hz tick. The robot treats it as an action with a counter, so it runs once even when it arrives repeatedly. A test measures it at under 0.2 s from the dashboard, from the behavior program and from a remote command during autonomous mode.

**Q7. How is the protocol kept consistent between C (the robot) and Python (the laptop)?**
Rule 9: a test compiles a small C++ program that includes `protocol.h` and compares the size and every field offset with the Python mirror. If someone changes one side only, the test fails. The cross-module test also compares enums, leg order and sensor slots between M1, M2, M3, M4 and M5.

**Q8. What is a "virtual robot" and why is it believable?**
It is a program that listens on the robot's UDP port and plays M2's role: it validates packets, clamps values, runs the action counter and the state machine, has a watchdog, a battery model and ToF sensors that ray-cast into a walled arena. The 18 angles come from M4's real gait code. The dashboard cannot tell it from the real robot because it sees only the protocol.

**Q9. What is the limit guard?**
The robot, not the dashboard, refuses what the legs cannot do (protocol rule 5). Before using a request the virtual robot checks a whole gait cycle with M4's IK and limit check. If a step is too high for the body height, it lowers the step height and reports it (`limited` bit, yellow note on the dashboard); if a curve needs shorter steps, it shortens the step and the turn together. So the robot never sends a pose outside the joint limits.

**Q10. Why does the twin show commanded angles and not real ones?**
The servos have no position feedback, so only the commanded angle is known. The documents promise exactly this. It means a stalled or disconnected servo would not be visible on the twin, which is a known limit.

**Q11. How is the 3D twin built?**
M1's URDF is generated from `geometry.yaml` (links, joints, limits, meshes). The page loads it with urdf-loader in three.js, sets the 18 joints by name from telemetry, rotates the body by roll, pitch and yaw, and sets the body height from the feet. Updates come at 25 Hz; the page interpolates between two telemetry packets so it moves smoothly. The promise is 5 Hz.

**Q12. How do you test a dashboard and a bridge without a robot?**
End-to-end tests start the real bridge and a virtual robot in one process and talk over real UDP and WebSocket: they check rates, arbitration, stop timing, the watchdog, clamping, calibration, recording and replay. For the page itself I ran a headless browser and read the Link card and the console.

**Q13. What is recording and replay for?**
The bridge writes every packet with a timestamp. `--robot replay` plays the last session back as a fake robot, so you can reproduce a problem and look at the plots without the robot. It is the main debugging tool when the real robot exists.

**Q14. What did you find that is wrong or open?**
The default step height (30 mm) is too high for the v1 legs, so the app starts at 20 mm; the battery config says 3S and the geometry says 2S; the project defines the standing height H in two ways; M2's firmware has fault bits that M5 and `protocol.h` do not know yet; the maze loop is not yet behind the protocol. None is hidden: they are in the README and in `STUDY.md` Part C.

**Q15. Is this real hardware?**
No. It is simulation only: virtual robots, a test camera stream, and (optionally) the physics robot in MuJoCo and M2's firmware core compiled for the PC. For the real robot the command is `--robot none --robot-host hexplorer.local --cam http://hexcam.local:81/stream`.

---------------------------------------------------------------------------------------------------

# PART E: HOW TO LEARN IT (about 5 hours)
1. Run the demo with `DEMO_GUIDE.md` (40 min). Click everything. Watch the Link card.
2. Read `interfaces/protocol.md` and `protocol.h` (30 min). Say the nine rules in your own words.
3. Read `bridge.py` (60 min): `handle`, `active_motion`, `build_command`, `action`. Draw the path of one W key press from the keyboard to a joint angle.
4. Read `sim/virtual_robot.py` `VirtualRobot` (45 min): `validate`, `update_state`, `tick`.
5. Read `KinematicMotion.guard` (30 min). Predict what happens at step height 40 mm, then try it.
6. Read `dashboard/app.js` and `twin.js` (45 min). Find where the STOP button sends its message.
7. Read `tests/test_system.py` (30 min). Pick the stop test and the watchdog test and explain how they measure time.
8. Break something on purpose and read the failure: flip a byte in the Python layout, drop the stale-source check, change the watchdog to 5 s (30 min).
9. Practice Part D out loud, in your own words (45 min).

# PART F: GLOSSARY
- **Bridge**: the single gateway program between the robot (UDP) and the laptop programs (WebSocket). **Dashboard**: the operator's web page. **Twin**: a 3D model that mirrors the robot's pose.
- **UDP**: a simple, fast network protocol with no resend. **WebSocket**: a two-way connection between a page and a server. **JSON**: text format for structured data. **MJPEG**: a video stream made of JPEG pictures.
- **Telemetry**: the robot's report (state, 18 angles, tilt, sensors, battery). **Command**: the laptop's full desired state. **Seq**: the packet number. **Action counter**: changes once per one-shot action.
- **Arbitration**: choosing which source controls the robot. **Stale**: older than 0.5 s. **Watchdog**: a timer that stops the robot if commands stop.
- **State machine**: boot, idle, armed, active, fault, estop. **E-stop**: emergency stop. **Fault bit**: one bit of the fault mask (for example `comm_lost`).
- **Virtual robot**: a program that plays the robot's side of the protocol. **Kinematic robot**: angles from M4's gait and IK, no physics. **Physics robot**: MuJoCo drives the legs with gravity and friction.
- **Limit guard**: the robot-side check that shortens a request the legs cannot do. **Commanded angle**: the angle the robot was told to go to (not measured).
- **URDF**: a robot description file (links, joints, meshes). **ToF ray**: a distance sensor's beam, cast into the arena.
- **Contract**: the shared definitions (`protocol.h`, `conventions.md`) that every module agrees on.
