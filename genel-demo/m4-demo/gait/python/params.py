"""M4 P6: the five gait parameters and the parameter manager (S5 of the M4 module specification).

P6 promise: "Five gait parameters, each with a visible effect". S5: "range checks; changes only at safe moments".

The five parameters (ranges from the repo's config/gait_params.yaml, read only; names as in interfaces/protocol.h):
    gait         tripod | wave          (ripple is a target, not available: refused)
    step_height  m, how high the foot lifts in the swing
    step_length  m, how far the foot moves per step (the sign, forward or backward, is part of the walking command)
    speed        cycles per second of the gait clock (the config's "0..1 scale" of the clock is used directly)
    body_height  m, OFFSET from the zero pose (0 = stand in the zero pose); becomes a femur-axis height inside the yaml's range

The manager does three things between a request and the legs:
1. RANGE CHECK. Every value is clamped to its range; a value that is not a number or an unknown gait is refused. Each change
   is reported in a note (protocol rule 5: the robot clamps what it cannot do).
2. LIMIT GUARD. A request is only accepted as far as a WHOLE gait cycle stays inside the joint limits (IK + limit check at 36
   phases): step height is lowered first, then step length. The note says what was changed and why.
3. SAFE MOMENTS. A new step length or step height is taken over by each leg separately when that leg is in mid-stance (foot
   on the ground, foot at the nominal position), where the foot position does not depend on either value: no foot jumps.
   Speed changes the clock rate (the phase stays continuous). Body height moves at a limited rate. A new gait type is
   started only after the robot has come to rest with all six feet down (step length and height go to 0 first, then the
   gait switches, then the old values come back), because the two gaits have different leg timing.
"""
import math
from dataclasses import dataclass, replace
from pathlib import Path

import yaml

import gait
import gait_path
import hexlib

GAITS = ["tripod", "wave"]
BODY_HEIGHT_RATE = 0.08          # m/s: how fast the body may rise or sink (the same rate M5's virtual robot uses)
CHECK_PHASES = 240               # a whole cycle is checked at this many phases (a bad band can be only 1% of the cycle wide)
MM = 0.001


def load_ranges(path=None):
    """The five parameters' ranges from config/gait_params.yaml (read only)."""
    path = Path(path) if path else hexlib.ROOT.parent / "config" / "gait_params.yaml"
    with open(path, encoding="utf-8") as f:
        c = yaml.safe_load(f)
    env = hexlib.GEOMETRY["operating_envelope"]
    zero_femur = hexlib.GEOMETRY["leg_chain"]["tibia_length"]["value"]       # femur axis height in the zero pose
    lo, hi = env["femur_axis_height_range"]["value"]
    return {"gaits": [g for g in c["gait_type"]["values"] if g in GAITS], "targets": c["gait_type"].get("targets", []),
            "step_height": (c["step_height"]["min"], c["step_height"]["max"]),
            "step_length": (c["step_length"]["min"], c["step_length"]["max"]),
            "speed": (c["speed"]["min"], c["speed"]["max"]),
            "body_height": (c["body_height"]["min"], c["body_height"]["max"]),
            "zero_femur_height": zero_femur, "femur_range": (lo, hi),
            "defaults": {"gait": c["gait_type"]["default"], "step_height": c["step_height"]["default"],
                         "step_length": c["step_length"]["default"], "speed": c["speed"]["default"],
                         "body_height": c["body_height"]["default"]}}


@dataclass(frozen=True)
class GaitParams:
    gait: str = "tripod"
    step_height: float = 0.015
    step_length: float = 0.04
    speed: float = 0.5
    body_height: float = 0.0       # offset from the zero pose, metres


def femur_height_for(body_height, ranges):
    """Femur-axis height above the floor for a body-height offset, kept inside the yaml's range."""
    lo, hi = ranges["femur_range"]
    return min(hi, max(lo, ranges["zero_femur_height"] + body_height))


_FIT_CACHE = {}


def fits(gait_name, step_length, step_height, femur_height):
    """True if all six legs stay inside the joint limits during a whole gait cycle."""
    key = (gait_name, round(step_length, 5), round(step_height, 5), round(femur_height, 5))
    if key not in _FIT_CACHE:
        ok = True
        for k in range(CHECK_PHASES):
            if any(s.status != 0 for s in gait.leg_states(k / CHECK_PHASES, gait_name, step_length, step_height, femur_height)):
                ok = False
                break
        _FIT_CACHE[key] = ok
    return _FIT_CACHE[key]


def _largest_fit(value, ok):
    """Largest multiple of 1 mm that is <= value and passes ok(); smaller values fit more easily, so bisect, then verify."""
    if ok(value):
        return value
    lo, hi = 0, int(math.floor(value / MM + 1e-9))          # find the largest n in [0, hi] with ok(n mm)
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if ok(mid * MM):
            lo = mid
        else:
            hi = mid - 1
    while lo > 0 and not ok(lo * MM):                        # the bisection assumed "fits" is monotone: make sure
        lo -= 1
    return lo * MM


def height_path(a, b, step=2 * MM):
    """The femur-axis heights the body passes on its way from a to b (both included)."""
    n = max(1, int(math.ceil(abs(b - a) / step - 1e-9)))
    return [a + (b - a) * k / n for k in range(n + 1)]


def fits_around(gait_name, step_length, step_height, h):
    """fits() at the two whole-millimetre heights next to h (the ramp checks per millimetre, not per tick)."""
    lo = math.floor(h / MM + 1e-9) * MM
    return fits(gait_name, step_length, step_height, lo) and (h - lo < 1e-9 or fits(gait_name, step_length, step_height, lo + MM))


def range_check(p, ranges):
    """Step 1: clamp every value to its range. Returns (clamped GaitParams, [notes])."""
    notes = []

    def clamp(name, v, lo, hi, unit=1.0, fmt="%.1f mm"):
        if v < lo or v > hi:
            nv = min(hi, max(lo, v))
            notes.append(("%s %s is outside %s to %s: using %s" % (name, fmt % (v / unit), fmt % (lo / unit), fmt % (hi / unit), fmt % (nv / unit))))
            return nv
        return v

    sh = clamp("step_height", p.step_height, *ranges["step_height"], MM)
    sl = clamp("step_length", abs(p.step_length), *ranges["step_length"], MM) * (1 if p.step_length >= 0 else -1)
    sp = clamp("speed", p.speed, *ranges["speed"], 1.0, "%.2f")
    bh = clamp("body_height", p.body_height, *ranges["body_height"], MM)
    # body height can only be as large or small as the legs allow: the yaml's femur-axis range
    eff = femur_height_for(bh, ranges) - ranges["zero_femur_height"]
    if abs(eff - bh) > 1e-9:
        notes.append("body_height %.1f mm is beyond the legs' range (femur axis %.0f to %.0f mm): using %.1f mm"
                     % (bh / MM, ranges["femur_range"][0] / MM, ranges["femur_range"][1] / MM, eff / MM))
        bh = eff
    g = p.gait
    if g not in ranges["gaits"]:
        why = "a target, not available yet" if g in ranges["targets"] else "unknown"
        notes.append("gait %r is %s: staying with %r" % (g, why, ranges["gaits"][0]))
        g = ranges["gaits"][0]
    return GaitParams(g, sh, sl, sp, bh), notes


def limit_guard(p, ranges, current_femur=None):
    """Step 2: keep the whole gait cycle inside the joint limits. Returns (accepted GaitParams, [notes]).
    The step values must fit at EVERY body height from current_femur to the requested one (the body passes through all
    of them, and the pose limits are not monotone in the height). Step height is lowered first, then step length."""
    notes = []
    g, sh, sl = p.gait, p.step_height, p.step_length
    target_h = femur_height_for(p.body_height, ranges)
    hs = height_path(current_femur, target_h) if current_femur is not None else [target_h]
    L = abs(sl)
    H = _largest_fit(sh, lambda v: all(fits(g, L, v, h) for h in hs))
    if H != sh:
        notes.append("step_height lowered from %.0f to %.0f mm: the legs reach their joint limits at this body height" % (sh / MM, H / MM))
    L = _largest_fit(L, lambda v: all(fits(g, v, H, h) for h in hs))
    if L != abs(sl):
        notes.append("step_length shortened from %.0f to %.0f mm: the legs reach their joint limits" % (abs(sl) / MM, L / MM))
    return GaitParams(g, H, L * (1 if sl >= 0 else -1), p.speed, p.body_height), notes


def check_request(p, ranges, current_femur=None):
    """Range check + limit guard in one call. Returns (accepted GaitParams, [notes])."""
    clamped, n1 = range_check(p, ranges)
    accepted, n2 = limit_guard(clamped, ranges, current_femur)
    return accepted, n1 + n2


def _crossed(prev, now, mark):
    """Did a phase that went from prev to now (mod 1) pass `mark`?"""
    return (prev < mark <= now) if prev <= now else (mark > prev or mark <= now)


class ParameterManager:
    """Takes requests for the five parameters and produces the six legs' joint angles, one tick at a time."""

    def __init__(self, initial=None, ranges=None):
        self.ranges = ranges or load_ranges()
        d = self.ranges["defaults"]
        start = initial or GaitParams(d["gait"], d["step_height"], d["step_length"], d["speed"], d["body_height"])
        self.notes = []
        self.wanted, notes = range_check(start, self.ranges)     # what was asked (clamped); the guard may grant less
        self.target, more = limit_guard(self.wanted, self.ranges)
        self.notes += notes + more
        self.gait = self.target.gait
        self.phase = 0.0
        self.femur = femur_height_for(self.target.body_height, self.ranges)
        self.L = {n: self.target.step_length for n in hexlib.LEG_ORDER}      # step length each leg is using now
        self.H = {n: self.target.step_height for n in hexlib.LEG_ORDER}
        offsets, _ = gait.gait_timing(self.gait)
        self._ph = {n: offsets[n] % 1.0 for n in hexlib.LEG_ORDER}      # each leg's own phase
        self.switching = False

    # ---------------------------------------------------------------- requests
    def request(self, **changes):
        """Ask for new parameter values (any subset). Returns the notes about what was clamped or reduced."""
        vals, notes = {}, []
        for k, v in changes.items():
            if k not in ("gait", "step_height", "step_length", "speed", "body_height"):
                raise ValueError("unknown parameter " + k)
            if k != "gait" and (isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)):
                notes.append("%s %r is not a number: ignored" % (k, v))
                continue
            vals[k] = v
        # Merge into what was ASKED before, not into what was granted: a step the guard shortened comes back by itself
        # when a later request (a higher body, say) leaves room for it.
        self.wanted, clamp_notes = range_check(replace(self.wanted, **vals), self.ranges)
        self.target, guard_notes = limit_guard(self.wanted, self.ranges, self.femur)
        notes += clamp_notes + guard_notes
        self.notes += notes
        return notes

    @property
    def settled(self):
        """True when every leg uses the requested values and the gait and body height have arrived."""
        return (not self.switching and self.gait == self.target.gait and abs(self.femur - femur_height_for(self.target.body_height, self.ranges)) < 1e-9
                and all(self.L[n] == self.target.step_length and self.H[n] == self.target.step_height for n in hexlib.LEG_ORDER))

    # ---------------------------------------------------------------- one tick
    def step(self, dt):
        """Advance by dt seconds. Returns the six LegState (angles, status, swing flag) in M4's leg order."""
        want_h = femur_height_for(self.target.body_height, self.ranges)
        nxt = self.femur + max(-BODY_HEIGHT_RATE * dt, min(BODY_HEIGHT_RATE * dt, want_h - self.femur))
        if abs(nxt - want_h) < 1e-12:
            nxt = want_h
        # the body only moves on while every leg's CURRENT step values fit the legs at the next height; if a leg still uses
        # larger values (it takes new ones at its next mid-stance), the body waits for it
        if nxt == self.femur or all(fits_around(self.gait, abs(l), h, nxt) for l, h in {(self.L[n], self.H[n]) for n in hexlib.LEG_ORDER}):
            self.femur = nxt

        if self.target.gait != self.gait:
            self.switching = True                         # come to rest first
        want_L = 0.0 if self.switching else self.target.step_length
        want_H = 0.0 if self.switching else self.target.step_height

        offsets, duty = gait.gait_timing(self.gait)
        self.phase = (self.phase + self.target.speed * dt) % 1.0
        for n in hexlib.LEG_ORDER:
            ph = (self.phase + offsets[n]) % 1.0
            if _crossed(self._ph[n], ph, duty / 2.0):      # mid-stance: the foot is on the ground at the nominal position
                self.L[n], self.H[n] = want_L, want_H
            self._ph[n] = ph

        if self.switching and all(self.L[n] == 0.0 and self.H[n] == 0.0 for n in hexlib.LEG_ORDER):
            self.gait = self.target.gait                  # all six feet are down and at the nominal position
            self.phase = 0.0
            offsets, duty = gait.gait_timing(self.gait)
            self._ph = {n: (self.phase + offsets[n]) % 1.0 for n in hexlib.LEG_ORDER}
            self.switching = False

        out = []
        for n in hexlib.LEG_ORDER:
            idx = hexlib.leg_index(n)
            ph = (self.phase + offsets[n]) % 1.0
            x, y, z, swing = gait_path.foot_target(n, ph, self.L[n], self.H[n], duty, self.femur)
            q = hexlib.ik(idx, x, y, z)
            status = -1 if q is None else hexlib.check_limits(q)
            out.append(gait.LegState(n, idx, (x, y, z), gait.leg_to_body(n, x, y), swing, status, q))
        return out


def settle(manager, dt=0.005, max_seconds=30.0):
    """Run until every requested value has arrived (a gait change takes about two cycles). Returns the seconds it took."""
    t = 0.0
    while not manager.settled and t < max_seconds:
        manager.step(dt)
        t += dt
    return t


def measure(manager, cycles=3, dt=0.005):
    """What a viewer sees over whole gait cycles: the numbers that show each parameter's effect. Call after settle()."""
    legs = hexlib.LEG_ORDER
    fwd = {n: hexlib.forward_dir_in_leg_frame(n) for n in legs}
    nom = {n: hexlib.nominal_foot(n, manager.femur) for n in legs}
    z_stance, z_all, along = [], [], {n: [] for n in legs}
    max_swing, starts, prev, t = 0, [], None, 0.0
    for _ in range(int(round(cycles / manager.target.speed / dt))):
        states = manager.step(dt)
        t += dt
        max_swing = max(max_swing, sum(s.swing for s in states))
        now = {s.name: s.swing for s in states}
        if prev is not None and now[legs[0]] and not prev[legs[0]]:
            starts.append(t)
        prev = now
        for s in states:
            z_all.append(s.foot_leg[2])
            if not s.swing:
                z_stance.append(s.foot_leg[2])
            n = s.name
            along[n].append((s.foot_leg[0] - nom[n][0]) * fwd[n][0] + (s.foot_leg[1] - nom[n][1]) * fwd[n][1])
    z0 = sum(z_stance) / len(z_stance)
    period = (starts[-1] - starts[0]) / (len(starts) - 1) if len(starts) > 1 else float("nan")
    return {"max_lift": max(z_all) - z0, "stance_z": z0, "max_swing_legs": max_swing, "cycle_hz": 1.0 / period,
            "stride": max(max(v) - min(v) for v in along.values()),
            "gait": manager.gait, "body_speed": gait.body_speed(manager.gait, manager.target.step_length, manager.target.speed)}
