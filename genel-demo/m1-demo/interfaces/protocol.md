# Protocol

Source: Design Manual, chapter 10. The exact binary layout lives in [`protocol.h`](protocol.h) and is
fixed jointly by M2 and M5. The Python mirror lives in `laptop/common/`.

## Links

| Link | Transport | Port | Nominal rate |
|---|---|---|---|
| Bridge → robot: commands | UDP | robot listens on 4210 | ~20 Hz |
| Robot → bridge: telemetry | UDP | bridge listens on 4211 | ~50 Hz |
| ESP32-CAM → perception, dashboard | HTTP MJPEG | `hexcam.local:81/stream` | ≥ 10 fps |
| Bridge ↔ laptop programs | WebSocket, JSON | 8765 | ~20 Hz to the UI |

Only the bridge talks UDP to the robot. Swapping the real robot for a virtual one changes nothing
above the bridge.

## Minimum message content

**Command (laptop → robot):** mode; armed or not; motion request (forward, sideways, turn); the five
gait parameters (gait type, step height, step length, speed, body height); a one-shot action (stand,
sit, crouch, self-right, stop) with a counter; feature switches (leveling, automatic self-righting,
ToF reflex).

**Telemetry (robot → laptop):**
- robot state and active faults; the last command received
- 18 commanded joint angles; foot positions; roll, pitch and yaw
- seven ToF distances, in slot order (manual 5.3)
- voltage, current, power and energy; battery state
- gait phase and which legs are swinging; upside-down flag; control-loop timing

**Calibration (laptop → robot):** set one servo to a raw angle — accepted only while idle.

## Laptop topics (WebSocket 8765)

| Topic | From → to | Content |
|---|---|---|
| `telemetry`  | bridge → all | decoded telemetry |
| `status`     | bridge → all | link state, latency, recording |
| `cmd_remote` | dashboard → bridge | gamepad or GUI motion |
| `cmd_auto`   | behavior → bridge | motion in autonomous mode |
| `params`     | dashboard → bridge | the five gait parameters |
| `mode`       | dashboard → bridge | mode, arm, actions |
| `perception` | perception → bridge → behavior, dashboard | obstacle and step info, walls, marker |

## Protocol rules

1. **Send state, not events.** Each command carries the full desired state; a lost packet is repaired by the next.
2. **One-shot actions use a counter**, so a lost or repeated packet never runs an action twice or not at all.
3. **Every packet carries a header with a version.** Mismatched packets are dropped; any layout change bumps the version.
4. **Fixed binary layout.** Little-endian, packed, no strings; new fields are appended, never reordered.
5. **The robot validates everything** it receives and clamps out-of-range values.
6. **The watchdog belongs to the robot.** No valid command within the timeout → stable stop, in every mode.
7. **The robot reports, the laptop displays.** The dashboard shows what the robot says, not what was sent.
8. **Only the bridge arbitrates** which command source is active; a stop always passes.
9. **C and Python definitions are checked against each other** by an automated test.
