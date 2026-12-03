"""Six-leg gaits (tripod, wave) on top of the single-foot path.

Pure functions, no drawing, so they can be tested without a window.
Body frame: x forward, y left. The robot walks along +x; the body stays at the origin and the
ground moves backward (so stance feet slide backward at the body speed).
"""
import math
from dataclasses import dataclass

import hexlib
from gait_path import foot_target

GAIT_NAMES = ["tripod", "wave"]
# Wave gait: one leg swings at a time, rear to front on the right side, then on the left side.
WAVE_ORDER = ["RR", "MR", "FR", "RL", "ML", "FL"]


def gait_timing(gait):
    """Return (phase offset per leg name, duty factor = fraction of the cycle on the ground)."""
    names = hexlib.LEG_ORDER
    if gait == "tripod":
        groups = hexlib.GEOMETRY["tripod_groups"]
        return {n: (0.0 if n in groups["A"] else 0.5) for n in names}, 0.5
    if gait == "wave":
        # leg phase = global phase + offset, so a bigger offset swings EARLIER: use minus to swing in WAVE_ORDER
        return {n: (-WAVE_ORDER.index(n) / 6.0) % 1.0 for n in names}, 5.0 / 6.0
    raise ValueError("unknown gait " + repr(gait))


def body_speed(gait, step_length, freq):
    """Body speed in m/s: one step length is covered while the foot is on the ground."""
    _, duty = gait_timing(gait)
    return step_length * freq / duty


@dataclass
class LegState:
    name: str
    index: int
    foot_leg: tuple      # foot target in the leg frame (x, y, z)
    foot_body: tuple     # foot in the body frame (x, y)
    swing: bool
    status: int          # 0 ok, 1 coxa, 2 femur, 3 tibia/table, -1 unreachable
    q: tuple             # joint angles (rad) or None


def leg_to_body(leg_name, x, y):
    leg = hexlib.GEOMETRY["legs"][leg_name]
    hx, hy = leg["hip_xy"]
    c, s = math.cos(leg["yaw"]), math.sin(leg["yaw"])
    return hx + c * x - s * y, hy + s * x + c * y


def leg_states(global_phase, gait, step_length, step_height, femur_height=None, yaw_step=0.0):
    offsets, duty = gait_timing(gait)
    out = []
    for name in hexlib.LEG_ORDER:
        idx = hexlib.leg_index(name)
        ph = (global_phase + offsets[name]) % 1.0
        x, y, z, swing = foot_target(name, ph, step_length, step_height, duty, femur_height, yaw_step)
        q = hexlib.ik(idx, x, y, z)
        status = -1 if q is None else hexlib.check_limits(q)
        out.append(LegState(name, idx, (x, y, z), leg_to_body(name, x, y), swing, status, q))
    return out
