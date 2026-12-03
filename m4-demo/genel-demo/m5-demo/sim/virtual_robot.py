"""Virtual robots that speak the real UDP protocol (manual 12.3, M5 S5).

    python sim/virtual_robot.py --kind fake        # step 1: synthetic telemetry, no motion code
    python sim/virtual_robot.py --kind kinematic   # step 2: M4's real gait + C inverse kinematics, no physics

The robot side is played the way M2 specifies it, so the bridge and dashboard cannot tell it from hardware:
- listens for commands on UDP 4210, sends telemetry to the bridge on UDP 4211 at about 50 Hz;
- validates every packet (magic, version, length), clamps values to config/ ranges (protocol rules 3 and 5);
- one-shot actions run once per counter change (rule 2);
- state machine boot -> idle -> armed -> active, plus estop; servos only move when armed;
- watchdog: no valid command for watchdog_timeout_s -> stable stop, flagged as fault comm_lost (rule 6, M2 P3).
The kinematic robot also has a pose in a small walled arena, so the seven ToF readings are simulated by ray casting.
"""
import argparse
import asyncio
import concurrent.futures
import math
import os
import random
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import hexproto as hp  # noqa: E402



def find_m4_dir():
    cands = [os.environ.get("HEX_M4_DIR"), hp.REPO / "m4-demo", hp.REPO.parent / "m4" / "m4-demo",
             hp.REPO.parent]  # genel-demo inside m4-demo (branch ali/m4-demo layout)
    for c in cands:
        if c and (Path(c) / "python" / "gait.py").exists():
            return Path(c)
    return None


def m4_geometry_matches(m4_dir):
    """M4 keeps its own copy of geometry.yaml (m4-demo/geometry.yaml). It must equal M1's file on main."""
    return (Path(m4_dir) / "geometry.yaml").read_bytes() == (hp.REPO / "geometry" / "geometry.yaml").read_bytes()


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


# ---------------------------------------------------------------- arena and ToF


class Arena:
    """A 1.6 m x 1.2 m walled box with one block inside. Walls are 2D segments; the floor is z = 0."""

    def __init__(self):
        w, h = 0.8, 0.6
        pts = [(-w, -h), (w, -h), (w, h), (-w, h)]
        self.segs = [(pts[i], pts[(i + 1) % 4]) for i in range(4)]
        bx, by, s = 0.45, 0.25, 0.1
        blk = [(bx - s, by - s), (bx + s, by - s), (bx + s, by + s), (bx - s, by + s)]
        self.segs += [(blk[i], blk[(i + 1) % 4]) for i in range(4)]

    def ray(self, ox, oy, oz, dx, dy, dz):
        best = math.inf
        horiz = math.hypot(dx, dy)
        if horiz > 1e-9:
            for (x1, y1), (x2, y2) in self.segs:
                ex, ey = x2 - x1, y2 - y1
                den = dx * ey - dy * ex
                if abs(den) < 1e-12:
                    continue
                t = ((x1 - ox) * ey - (y1 - oy) * ex) / den   # along the ray (3D length, since d is a unit vector)
                u = ((x1 - ox) * dy - (y1 - oy) * dx) / den   # along the wall
                if t > 0 and 0 <= u <= 1:
                    best = min(best, t)
        if dz < -1e-9:
            best = min(best, oz / -dz)
        return best


# ---------------------------------------------------------------- motion models


class FakeMotion:
    """Step 1 robot: synthetic joint angles that look like walking. No kinematics."""

    name = "fake"

    def __init__(self, geom):
        self.phase = 0.0
        self.q = [0.0, 0.2, -0.45] * 6
        self.feet = []
        for leg in hp.LEG_ORDER:
            g = geom["legs"][leg]
            self.feet += [g["hip_xy"][0] * 1.4, g["hip_xy"][1] * 1.4, -hp.standing_height(geom)]
        self.swing_mask = 0
        self.flags = 0
        self.v_actual, self.w_actual = 0.0, 0.0
        self.group_a = geom["tripod_groups"]["A"]

    def step(self, dt, cmd, walking, femur_height):
        v = clamp(cmd["v_forward"], -0.06, 0.06) if walking else 0.0
        w = clamp(cmd["yaw_rate"], -0.4, 0.4) if walking else 0.0
        self.v_actual, self.w_actual = v, w
        if walking and (abs(v) > 1e-4 or abs(w) > 1e-4):
            self.phase = (self.phase + dt * cmd["speed"]) % 1.0
        a = 2 * math.pi * self.phase
        self.swing_mask = 0
        for i in range(6):
            off = 0.0 if hp.LEG_ORDER[i] in self.group_a else math.pi
            moving = walking and (abs(v) > 1e-4 or abs(w) > 1e-4)
            s = math.sin(a + off) if moving else 0.0
            self.q[3 * i] = 0.25 * s
            self.q[3 * i + 1] = 0.2 + (0.3 * max(0.0, s) if moving else 0.0)
            self.q[3 * i + 2] = -0.45 - (0.2 * max(0.0, s) if moving else 0.0)
            if moving and s > 0:
                self.swing_mask |= 1 << i
        return self.q


class KinematicMotion:
    """Step 2 robot: M4's gait generator and C inverse kinematics, called exactly as M4's demos call them.

    Two things a real robot's firmware has to do on top of M4's demo code (protocol rule 5: the robot clamps what it
    cannot do), played here so the demo never commands a pose outside the joint limits:
    - Limit guard: before a request is used, a whole gait cycle is checked with M4's IK and limit check. If it does
      not fit, the step height is lowered first (a setting the legs cannot do at this body height), then step length
      and turn are shortened together (M4 STATUS: "curves are done with short steps"). The check runs in a worker
      thread and is cached, so the 50 Hz loop never waits for it; until a new answer is ready the robot keeps the
      last checked step (a few tens of ms).
    - Smooth changes: step, turn, step height and body height move towards their targets at a finite rate, so
      starting, stopping, a key press or a slider jump never makes the legs jump. Stopping finishes the step.
    """

    name = "kinematic"
    CHECK_PHASES = 72   # dense enough that the wave gait's short swing (1/6 cycle) is sampled 12 times
    # how fast the gait inputs may change (per second); about a third of a second from rest to a full step
    RATE = {"step": 0.15, "yaw": math.radians(60.0), "height": 0.08, "femur": 0.05}

    def __init__(self, geom, m4_dir):
        sys.path.insert(0, str(m4_dir / "python"))
        import gait  # noqa: E402  (M4)
        import hexlib  # noqa: E402  (M4, loads the C library)
        self.gait, self.hexlib = gait, hexlib
        env = geom["operating_envelope"]
        self.h_range = env["femur_axis_height_range"]["value"]
        self.max_rate = geom["servo"]["no_load_speed"]["value"]  # rad/s (yaml: 13.09 = 0.08 s per 60 deg)
        self.phase = 0.0
        self.q = None
        self.feet = [0.0] * 18
        self.swing_mask = 0
        self.flags = 0
        self.v_actual, self.w_actual = 0.0, 0.0
        self.max_yaw_step = math.radians(15.0)  # M4: turn in place is fine up to 20 deg per step; 15 used
        self.s = {"step": 0.0, "yaw": 0.0, "height": 0.0, "femur": None}  # smoothed gait inputs
        self.limited = False   # the last request was reduced by the limit guard
        self._fits = {}
        self._guarded = {}     # request key -> guard() result, filled by the worker
        self._pending = set()
        self._last_guard = None
        self._pool = concurrent.futures.ThreadPoolExecutor(1, thread_name_prefix="limit-guard")

    # ---- limit guard
    def fits(self, gname, step, yaw, height, femur):
        """True if a whole gait cycle with these inputs stays reachable and inside the joint limits (cached)."""
        # 1 mm and 1 deg steps; the step is rounded up (away from zero) so a "fits" answer is never optimistic
        key = (gname, math.copysign(math.ceil(abs(step) * 1000 - 1e-9), step), math.copysign(math.ceil(abs(math.degrees(yaw)) - 1e-9), yaw),
               math.ceil(height * 1000 - 1e-9), round(femur * 1000))
        r = self._fits.get(key)
        if r is None:
            step, yaw = key[1] / 1000, math.radians(key[2])
            height, femur = key[3] / 1000, key[4] / 1000
            n = self.CHECK_PHASES
            r = all(ls.q is not None and ls.status == 0 for i in range(n)
                    for ls in self.gait.leg_states(i / n, gname, step, height, femur, yaw))
            if len(self._fits) > 20000:
                self._fits.clear()
            self._fits[key] = r
        return r

    def guard(self, gname, step, yaw, height, femur):
        """Largest request of the same shape that fits. Returns (step, yaw, height, limited).

        limited is only True when the settings themselves do not fit (step height or step length too big for this
        body height even walking straight); shortening a step to walk a curve is normal and not reported.
        """
        if self.fits(gname, step, yaw, height, femur):
            return step, yaw, height, False
        limited = not self.fits(gname, step, 0.0, height, femur)
        if not self.fits(gname, 0.0, 0.0, height, femur):   # too high even when stepping in place
            lo, hi = 0.0, height
            for _ in range(6):
                mid = (lo + hi) / 2
                lo, hi = (mid, hi) if self.fits(gname, 0.0, 0.0, mid, femur) else (lo, mid)
            height = max(0.0, lo - 0.001)   # 1 mm margin: the cycle check samples the path
        if not self.fits(gname, step, yaw, height, femur):  # shorten step and turn together
            lo, hi = 0.0, 1.0
            for _ in range(6):
                mid = (lo + hi) / 2
                lo, hi = (mid, hi) if self.fits(gname, step * mid, yaw * mid, height, femur) else (lo, mid)
            lo = max(0.0, lo - 0.05)        # margin, as above
            step, yaw = step * lo, yaw * lo
        return step, yaw, height, limited

    def guarded(self, gname, step, yaw, height, femur):
        """guard() without waiting: the cached answer, or the last one while the worker checks the new request."""
        # body height rounded down to 2 mm (a lower body is the stricter case), the rest to 1 mm / 1 deg
        key = (gname, round(step * 1000), round(math.degrees(yaw)), round(height * 1000),
               math.floor(femur * 500) / 500)
        r = self._guarded.get(key)
        if r is None:
            if key not in self._pending:
                self._pending.add(key)
                fut = self._pool.submit(self.guard, gname, step, yaw, height, key[4])
                fut.add_done_callback(lambda f, k=key: (self._guarded.__setitem__(k, f.result()),
                                                        self._pending.discard(k)))
            last = self._last_guard
            if last is None or last[0] != gname:
                return 0.0, 0.0, 0.0, False   # nothing checked yet for this gait: wait in place
            step0, yaw0, h0, lim0 = last[1]
            # keep the last checked step, but never more than now asked for
            return (math.copysign(min(abs(step0), abs(step)), step) if step0 * step > 0 else 0.0,
                    math.copysign(min(abs(yaw0), abs(yaw)), yaw) if yaw0 * yaw > 0 else 0.0,
                    min(h0, height), lim0)
        if len(self._guarded) > 5000:
            self._guarded.clear()
        self._last_guard = (gname, r)
        return r

    def safe_step_height(self, step_length, femur, gaits=("tripod", "wave")):
        """Highest step height (whole mm) that fits walking straight with this step length, for every gait."""
        best = 0.0
        for mm in range(0, 61):
            if all(self.fits(g, step_length, 0.0, mm / 1000, femur) for g in gaits if g in self.gait.GAIT_NAMES):
                best = mm / 1000
            else:
                break
        return max(0.0, best - 0.001)   # 1 mm margin, as in guard(): the check samples the path

    # ---- one control tick
    def step(self, dt, cmd, walking, femur_height):
        gname = hp.GAITS[cmd["gait"]] if hp.GAITS[cmd["gait"]] in self.gait.GAIT_NAMES else "tripod"
        _, duty = self.gait.gait_timing(gname)
        freq = max(cmd["speed"], 0.05)  # gait cycles per second (M4 convention)
        v = cmd["v_forward"] if walking else 0.0
        w = cmd["yaw_rate"] if walking else 0.0
        # The motion request is a body speed; the step that gives it is capped by the live step-length parameter.
        L = cmd["step_length"]
        t_step = clamp(v * duty / freq, -L, L)
        t_yaw = clamp(w * duty / freq, -self.max_yaw_step, self.max_yaw_step)
        wants = abs(t_step) > 1e-4 or abs(t_yaw) > 1e-4
        t_height = cmd["step_height"] if wants else 0.0
        s = self.s
        if s["femur"] is None:
            s["femur"] = femur_height
        s["femur"] += clamp(femur_height - s["femur"], -self.RATE["femur"] * dt, self.RATE["femur"] * dt)
        if wants:
            t_step, t_yaw, t_height, self.limited = self.guarded(gname, t_step, t_yaw, t_height,
                                                                 min(s["femur"], femur_height))
        else:
            self.limited = False
        for k, t in (("step", t_step), ("yaw", t_yaw), ("height", t_height)):
            s[k] += clamp(t - s[k], -self.RATE[k] * dt, self.RATE[k] * dt)
        step, yaw_step, height = s["step"], s["yaw"], s["height"]
        moving = abs(step) > 1e-4 or abs(yaw_step) > 1e-4 or height > 1e-4   # finish the step before standing
        if moving:
            self.phase = (self.phase + dt * freq) % 1.0
        else:
            step, yaw_step, height = 0.0, 0.0, 0.0
        self.v_actual = step * freq / duty if moving else 0.0
        self.w_actual = yaw_step * freq / duty if moving else 0.0
        states = {ls.name: ls for ls in self.gait.leg_states(self.phase, gname, step, height, s["femur"], yaw_step)}
        target, self.flags, self.swing_mask = [], 0, 0
        for i, name in enumerate(hp.LEG_ORDER):   # wire order (conventions.md), not M4's internal order
            ls = states[name]
            if ls.q is None:
                self.flags |= 1 << 5
                target += list(self.q[3 * i:3 * i + 3]) if self.q else [0.0, 0.0, 0.0]
                continue
            if ls.status != 0:
                self.flags |= 1 << 1
            target += list(ls.q)
            if ls.swing and moving:
                self.swing_mask |= 1 << i
        if self.limited:
            self.flags |= 1 << 6
        # servos have a finite speed: rate-limit so a stop or a parameter jump does not teleport the legs
        if self.q is None:
            self.q = target
        else:
            lim = self.max_rate * dt
            self.q = [a + clamp(b - a, -lim, lim) for a, b in zip(self.q, target)]
        for i, name in enumerate(hp.LEG_ORDER):
            m4i = self.hexlib.leg_index(name)
            p = self.hexlib.fk(m4i, *self.q[3 * i:3 * i + 3])
            if p is not None:
                self.feet[3 * i:3 * i + 3] = self.hexlib.leg_to_body(m4i, *p)
        return self.q


# ---------------------------------------------------------------- robot


class VirtualRobot(asyncio.DatagramProtocol):
    def __init__(self, motion, bridge_host="127.0.0.1", telemetry_port=hp.PORT_TELEMETRY, rate_hz=50.0,
                 watchdog_s=None, boot_s=1.0, battery_start=None, battery_drain=1.0, seed=0):
        self.motion = motion
        self.bridge = (bridge_host, telemetry_port)
        self.rate_hz = rate_hz
        net = hp.network_config()
        self.watchdog_s = watchdog_s if watchdog_s is not None else net["watchdog_timeout_s"]
        self.boot_s = boot_s
        self.cfg = hp.gait_param_config()
        self.bat = hp.battery_config()
        self.geom = hp.geometry()
        env = self.geom["operating_envelope"]
        self.h_zero = hp.zero_pose_femur_height(self.geom)   # body_height is an offset from the zero pose
        self.h_range = env["femur_axis_height_range"]["value"]
        self.femur_z = self.geom["leg_chain"]["femur_axis_offset_z"]["value"]
        self.arena = Arena()
        self.rng = random.Random(seed)
        self.transport = None
        self.t0 = time.monotonic()
        self.state = 0  # boot
        self.cmd = hp.default_command()
        self.last_valid = None
        self.last_counter = None
        self.crouch = False
        self.seq = 0
        self.dropped = 0
        self.calibration_log = []
        self.actions_run = []
        self.x, self.y, self.yaw = -0.4, -0.3, 0.0
        self.roll = self.pitch = 0.0
        self.voltage = battery_start if battery_start is not None else self.bat["full_v"]
        self.v_filt = self.voltage
        self.energy = 0.0
        self.battery_drain = battery_drain
        self.current = 0.3
        self.moving_since = None
        self.idle_since = None

    # ---- UDP in

    def connection_made(self, transport):
        self.transport = transport

    def datagram_received(self, data, addr):
        kind, msg = hp.decode(data)
        if kind is None:
            self.dropped += 1
            return
        self.bridge = (addr[0], self.bridge[1])  # telemetry goes back to whoever commands us
        if kind == hp.MSG_CALIBRATION:
            if hp.STATES[self.state] == "idle" and 0 <= msg["servo"] < 18 and math.isfinite(msg["raw_angle"]):
                self.calibration_log.append((msg["servo"], msg["raw_angle"]))
            else:
                self.dropped += 1
            return
        if kind != hp.MSG_COMMAND:
            self.dropped += 1
            return
        if not all(math.isfinite(v) for v in msg.values() if isinstance(v, float)):
            self.dropped += 1
            return
        self.cmd = self.validate(msg)
        self.last_valid = time.monotonic()
        if msg["action_counter"] != self.last_counter:
            if self.last_counter is not None or msg["action"] != 0:
                self.run_action(hp.ACTIONS[self.cmd["action"]])
            self.last_counter = msg["action_counter"]

    def validate(self, m):
        c = dict(m)
        c["mode"] = 1 if m["mode"] == 1 else 0
        c["armed"] = 1 if m["armed"] else 0
        c["gait"] = m["gait"] if m["gait"] in (0, 1) else 0  # ripple is a target, not implemented
        for k in ("step_height", "step_length", "speed", "body_height"):
            c[k] = clamp(m[k], self.cfg[k]["min"], self.cfg[k]["max"])
        c["v_forward"] = clamp(m["v_forward"], -0.1, 0.1)
        c["v_sideways"] = clamp(m["v_sideways"], -0.1, 0.1)
        c["yaw_rate"] = clamp(m["yaw_rate"], -1.0, 1.0)
        c["action"] = m["action"] if m["action"] < len(hp.ACTIONS) else 0
        return c

    def run_action(self, name):
        self.actions_run.append(name)
        if name == "stop":
            self.state = hp.STATES.index("estop")
        elif name == "crouch":
            self.crouch = True
        elif name in ("stand", "sit"):
            self.crouch = name == "sit"
        # self_right was cancelled by the team (servo cost); climb is a proposed action: both are ignored here

    # ---- control loop

    def comm_ok(self, now):
        return self.last_valid is not None and now - self.last_valid <= self.watchdog_s

    def update_state(self, now):
        s = hp.STATES[self.state]
        if s == "boot":
            if now - self.t0 >= self.boot_s:
                self.state = hp.STATES.index("idle")
            return
        armed = self.cmd["armed"] and self.comm_ok(now)
        if s == "estop":
            if not self.cmd["armed"]:  # disarm clears the e-stop
                self.state = hp.STATES.index("idle")
            return
        if not self.cmd["armed"]:
            self.state = hp.STATES.index("idle")
            return
        wants_motion = abs(self.cmd["v_forward"]) > 1e-4 or abs(self.cmd["yaw_rate"]) > 1e-4
        if s == "idle":
            self.state = hp.STATES.index("armed")
        elif s == "armed" and wants_motion and armed:
            self.state = hp.STATES.index("active")
        elif s == "active" and not (wants_motion and armed):
            if self.idle_since is None:
                self.idle_since = now
            if now - self.idle_since > 1.0:
                self.state = hp.STATES.index("armed")
        if wants_motion and armed:
            self.idle_since = None

    def tick(self, dt):
        t_start = time.perf_counter()
        now = time.monotonic()
        self.update_state(now)
        s = hp.STATES[self.state]
        walking = s in ("armed", "active") and self.comm_ok(now)
        h = self.h_range[0] if self.crouch else clamp(self.h_zero + self.cmd["body_height"], *self.h_range)
        q = self.motion.step(dt, self.cmd, walking, h)
        # pose in the arena (dead reckoning of the commanded motion)
        v, w = self.motion.v_actual, self.motion.w_actual
        self.yaw = math.atan2(math.sin(self.yaw + w * dt), math.cos(self.yaw + w * dt))
        nx, ny = self.x + v * math.cos(self.yaw) * dt, self.y + v * math.sin(self.yaw) * dt
        if abs(nx) < 0.7 and abs(ny) < 0.5 and not (0.25 < nx < 0.65 and 0.05 < ny < 0.45):
            self.x, self.y = nx, ny  # the body stops at walls instead of passing through them
        # small simulated body sway from the swing legs (no physics in this robot)
        sw = self.motion.swing_mask
        left = sum(1 for i in range(3) if sw & (1 << i))
        right = sum(1 for i in range(3, 6) if sw & (1 << i))
        target_roll = 0.012 * (left - right)
        target_pitch = -0.4 * (v / 0.1) * 0.02
        a = min(1.0, dt * 8)
        self.roll += (target_roll - self.roll) * a + self.rng.gauss(0, 0.0007)
        self.pitch += (target_pitch - self.pitch) * a + self.rng.gauss(0, 0.0007)
        # power: idle electronics + servos holding + walking load
        servo_on = s in ("armed", "active")
        target_i = 0.25 + (0.6 if servo_on else 0.0) + (1.8 * self.cmd["speed"] if abs(v) + abs(w) > 1e-4 else 0.0)
        self.current += (target_i - self.current) * min(1.0, dt * 5) + self.rng.gauss(0, 0.02)
        self.current = max(0.05, self.current)
        cells = self.bat["cells"]
        self.voltage -= self.battery_drain * self.current * dt * 2e-4 * cells
        v_bus = self.voltage - 0.08 * cells * self.current
        self.v_filt += (v_bus - self.v_filt) * min(1.0, dt / self.bat["filter_time_s"])
        self.energy += v_bus * self.current * dt / 3600.0
        bstate = 2 if self.v_filt <= self.bat["cutoff_v"] else 1 if self.v_filt <= self.bat["warning_v"] else 0
        faults = self.motion.flags
        if self.last_valid is not None and not self.comm_ok(now):
            faults |= 1 << 0
        if bstate >= 1:
            faults |= 1 << 2
        if bstate == 2:
            faults |= 1 << 3
        if s == "estop":
            faults |= 1 << 4
        loop_us = int((time.perf_counter() - t_start) * 1e6)
        self.send_telemetry(now, q, v_bus, bstate, faults, loop_us)

    def tof(self):
        body_h = -min(self.motion.feet[2::3])
        out = []
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        units = self.geom["sensors"]["tof"]["units"]
        lo, hi = self.geom["sensors"]["tof"]["range_m"]
        for u in units:
            px, py, pz = u["pos"]
            dx, dy, dz = u["dir"]
            ox, oy = self.x + c * px - s * py, self.y + s * px + c * py
            wx, wy = c * dx - s * dy, s * dx + c * dy
            d = self.arena.ray(ox, oy, body_h + pz, wx, wy, dz) + self.rng.gauss(0, 0.003)
            out.append(int(d * 1000) if lo <= d <= hi else hp.TOF_INVALID)
        return out

    def send_telemetry(self, now, q, v_bus, bstate, faults, loop_us):
        self.seq += 1
        t = hp.header(hp.MSG_TELEMETRY, self.seq)
        t.update(t_ms=int((now - self.t0) * 1000) & 0xFFFFFFFF, state=self.state, faults=faults,
                 last_cmd_seq=self.cmd["seq"], q_cmd=q, foot_pos=self.motion.feet,
                 roll=self.roll, pitch=self.pitch, yaw=self.yaw, upside_down=0, tof_mm=self.tof(),
                 bus_voltage=v_bus, current=self.current, power=v_bus * self.current, energy=self.energy,
                 battery_state=bstate, gait_phase=self.motion.phase, swing_mask=self.motion.swing_mask,
                 loop_time_us=min(loop_us, 0xFFFF))
        if self.transport is not None:
            self.transport.sendto(hp.pack(hp.TELEMETRY, t), self.bridge)

    async def run(self):
        period = 1.0 / self.rate_hz
        nxt = time.monotonic()
        last = nxt
        while True:
            now = time.monotonic()
            self.tick(min(now - last, 0.1))
            last = now
            nxt += period
            await asyncio.sleep(max(0.0, nxt - time.monotonic()))


def make_motion(kind, geom):
    if kind == "fake":
        return FakeMotion(geom)
    m4 = find_m4_dir()
    if m4 is None:
        raise SystemExit("kinematic robot needs M4's m4-demo folder (set HEX_M4_DIR) and setup_m4.py")
    if not m4_geometry_matches(m4):
        print("WARNING: m4-demo/geometry.yaml differs from geometry/geometry.yaml on main: M4's IK uses its own copy. "
              "Copy M1's file over M4's and run setup_m4.py again.")
    return KinematicMotion(geom, m4)


async def serve(kind="kinematic", host="0.0.0.0", port=hp.PORT_COMMAND, bridge_host="127.0.0.1",
                telemetry_port=hp.PORT_TELEMETRY, **kw):
    geom = hp.geometry()
    robot = VirtualRobot(make_motion(kind, geom), bridge_host, telemetry_port, **kw)
    loop = asyncio.get_running_loop()
    transport, _ = await loop.create_datagram_endpoint(lambda: robot, sock=hp.udp_socket(host, port))
    task = asyncio.create_task(robot.run())
    return robot, transport, task


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--kind", choices=["fake", "kinematic"], default="kinematic")
    ap.add_argument("--port", type=int, default=hp.PORT_COMMAND)
    ap.add_argument("--bridge", default="127.0.0.1", help="bridge host until the first command arrives")
    ap.add_argument("--battery-start", type=float, help="start voltage, e.g. 10.9 to show the warning quickly")
    ap.add_argument("--battery-drain", type=float, default=1.0, help="drain speed factor (e.g. 200 for a demo)")
    a = ap.parse_args()

    async def go():
        robot, _, task = await serve(a.kind, port=a.port, bridge_host=a.bridge,
                                     battery_start=a.battery_start, battery_drain=a.battery_drain)
        print(f"{a.kind} robot: commands on UDP {a.port}, telemetry to {a.bridge}:{hp.PORT_TELEMETRY} at 50 Hz")
        await task

    try:
        asyncio.run(go())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()