#!/usr/bin/env python3
"""MuJoCo step 2: does the robot stand, and how hard do the servos work?

Puts the robot on the floor in the standing pose (joint angles from the C IK), commands the same angles
as servo targets, and lets the physics run. Reports height, tilt, foot contacts and servo torque.

Run (see README, ./mj.sh sets up MuJoCo):
  ./mj.sh python/mujoco_stand.py                  # one stand at nominal height and reach
  ./mj.sh python/mujoco_stand.py --sweep          # stance reach 15..40 mm: where do the servos run out?
  ./mj.sh python/mujoco_stand.py --view           # watch it in the MuJoCo window
"""
import argparse
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
import hexlib  # noqa: E402
import gen_mujoco  # noqa: E402
import os
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

PARTS = ("coxa", "femur", "tibia")


_HERE = os.path.dirname(os.path.abspath(__file__))
# M1's model (real CAD meshes). Searched in this order: a geometry/ folder next to m4-demo (M4 alone with M1's files),
# M1's own demo folder in the combined repo, a local copy in m1_model/ (git-ignored).
_M1_REL = os.path.join("geometry", "models", "hexplorer.xml")
M1_XML_CANDIDATES = [os.path.join(_HERE, "..", "..", _M1_REL),
                     os.path.join(_HERE, "..", "..", "..", "m1-demo", _M1_REL),
                     os.path.join(_HERE, "..", "m1_model", _M1_REL)]
DEFAULT_SOURCE = "m1"      # agreed default: M1's CAD model. "mine" = the simple model generated from geometry.yaml


def find_m1_xml():
    """Path of M1's hexplorer.xml, or None if no copy is found."""
    return next((p for p in M1_XML_CANDIDATES if os.path.exists(p)), None)


def add_geoms(xml, geoms):
    """Put extra geom XML (strings) into the world of a model's XML."""
    return xml.replace("</worldbody>", "".join(geoms) + "</worldbody>", 1)


def add_step(xml, x_start, height):
    """Add a wide step (a box that starts at x_start metres in front of the body origin and goes on) to a model's XML."""
    return add_geoms(xml, [step_geom(x_start, height)])


def step_geom(x_start, height):
    return ('<geom name="step" type="box" pos="%g 0 %g" size="2 1 %g" rgba="0.8 0.5 0.3 1" '
            'contype="1" conaffinity="1" friction="0.8 0.02 0.001"/>' % (x_start + 2.0, height / 2, height / 2))


WALL_THICKNESS = 0.010
WALL_HEIGHT = 0.100


def wall_geoms(segments):
    """XML boxes for wall segments [(x1, y1, x2, y2), ...] in metres (world frame, robot starts at the origin).
    Each box is WALL_THICKNESS thick and WALL_HEIGHT high, centred on its segment, and a little longer than it so that
    walls meeting at a corner leave no gap. Geoms are named wall_0, wall_1, ..."""
    out = []
    for i, (x1, y1, x2, y2) in enumerate(segments):
        length = math.hypot(x2 - x1, y2 - y1) + WALL_THICKNESS
        out.append('<geom name="wall_%d" type="box" pos="%g %g %g" euler="0 0 %g" size="%g %g %g" '
                   'rgba="0.55 0.55 0.6 1" contype="1" conaffinity="1" friction="0.8 0.02 0.001"/>' % (
                       i, (x1 + x2) / 2, (y1 + y2) / 2, WALL_HEIGHT / 2, math.atan2(y2 - y1, x2 - x1),
                       length / 2, WALL_THICKNESS / 2, WALL_HEIGHT / 2))
    return out


def load_model(source=None, step=None, walls=None):
    """source "m1": M1's model with the real CAD meshes (the default; see find_m1_xml for where it is looked for).
    source "mine": simple model generated from geometry.yaml (tools/gen_mujoco.py).
    If source is not given, the environment variable HX_MODEL decides (the --my-model flag sets it to "mine"), else "m1".
    step = (x_start, height): a wide step in the way. walls = [(x1, y1, x2, y2), ...]: wall segments (see wall_geoms)."""
    source = source or os.environ.get("HX_MODEL", DEFAULT_SOURCE)
    extra = ([step_geom(*step)] if step else []) + (wall_geoms(walls) if walls else [])
    if source == "m1":
        path = find_m1_xml()
        if path is None:
            raise FileNotFoundError("M1 model not found (looked for %s). Put M1's geometry/ folder next to m4-demo, "
                                    "or use the simple model: --my-model" % ", ".join(os.path.normpath(p) for p in M1_XML_CANDIDATES))
        if not extra:
            return mujoco.MjModel.from_xml_path(path)
        with open(path) as f:
            text = f.read()
        text = text.replace('meshdir="meshes"', 'meshdir="%s"' % os.path.join(os.path.dirname(path), "meshes"))
        return mujoco.MjModel.from_xml_string(add_geoms(text, extra))
    xml = gen_mujoco.build_xml(hexlib.GEOMETRY)
    return mujoco.MjModel.from_xml_string(add_geoms(xml, extra) if extra else xml)


def stand_angles(reach, height, raised=(), lift=0.015):
    """Joint angles for all legs for a foot `reach` metres out from the femur axis, femur axis `height` above ground.
    Legs named in `raised` have the foot lifted by `lift` metres (so the others carry the weight).
    Returns {leg: (q1, q2, q3)} or raises if a leg cannot reach."""
    g = hexlib.GEOMETRY
    nominal_reach = g["operating_envelope"]["nominal_stance_reach"]["value"]
    out = {}
    for leg in hexlib.LEG_ORDER:
        x, y, z = hexlib.nominal_foot(leg, height)
        q = hexlib.ik(hexlib.leg_index(leg), x - nominal_reach + reach, y, z + (lift if leg in raised else 0.0))
        if q is None:
            raise ValueError("leg %s cannot reach reach=%.1f mm height=%.1f mm" % (leg, reach * 1000, height * 1000))
        out[leg] = q
    return out


def place(model, data, angles, height):
    """Reset, set joints to the standing pose, torso at the matching height, servo targets = the pose."""
    mujoco.mj_resetData(model, data)
    oz = hexlib.GEOMETRY["leg_chain"]["femur_axis_offset_z"]["value"]
    data.qpos[0:3] = [0.0, 0.0, height - oz]
    data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    for leg, q in angles.items():
        for part, a in zip(PARTS, q):
            data.qpos[model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "%s_%s" % (leg, part))]] = a
            data.ctrl[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "%s_%s" % (leg, part))] = a
    mujoco.mj_forward(model, data)


def feet_on_floor(model, data):
    floor = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    feet = {mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, leg + "_foot"): leg for leg in hexlib.LEG_ORDER}
    touching = set()
    for c in data.contact[:data.ncon]:
        for a, b in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
            if a == floor and b in feet:
                touching.add(feet[b])
    return touching


def stand(reach=None, height=None, seconds=3.0, model=None, raised=()):
    """Run a stand test, return a dict of measurements averaged over the last half second.
    raised: legs held 15 mm in the air (a tripod stance carries the weight on the other three)."""
    g = hexlib.GEOMETRY
    env = g["operating_envelope"]
    reach = env["nominal_stance_reach"]["value"] if reach is None else reach
    height = env["nominal_femur_axis_height"]["value"] if height is None else height
    model = model or load_model()
    data = mujoco.MjData(model)
    angles = stand_angles(reach, height, raised)
    place(model, data, angles, height)
    torso = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "torso")
    stall = g["servo"]["stall_torque"]["value"]
    n = int(seconds / model.opt.timestep)
    tail = int(0.5 / model.opt.timestep)
    rec = {"z": [], "force": [], "err": [], "tilt": [], "feet": []}
    for i in range(n):
        mujoco.mj_step(model, data)
        if i >= n - tail:
            R = data.xmat[torso].reshape(3, 3)
            rec["z"].append(data.xpos[torso][2])
            rec["tilt"].append(math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2])))))
            rec["force"].append(data.actuator_force.copy())
            rec["err"].append(np.array([data.qpos[model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "%s_%s" % (leg, p))]]
                                        - angles[leg][k] for leg in hexlib.LEG_ORDER for k, p in enumerate(PARTS)]))
            rec["feet"].append(len(feet_on_floor(model, data)))
    if not np.all(np.isfinite(data.qpos)):
        raise RuntimeError("simulation blew up")
    force = np.abs(np.array(rec["force"])).mean(axis=0)          # mean |torque| per actuator (18)
    peak = np.abs(np.array(rec["force"])).max(axis=0)
    names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i) for i in range(model.nu)]
    # torque statistics only over the legs that carry weight
    by_part = {p: [force[i] for i, nm in enumerate(names) if nm.endswith("_" + p) and nm.split("_")[0] not in raised] for p in PARTS}
    err = np.degrees(np.abs(np.array(rec["err"]).mean(axis=0)))
    oz = g["leg_chain"]["femur_axis_offset_z"]["value"]
    return {
        "reach": reach, "height": height, "stall": stall,
        "femur_axis_height": float(np.mean(rec["z"])) + oz,
        "tilt_deg": float(np.max(rec["tilt"])),
        "feet": int(min(rec["feet"])),
        "torque": {p: (max(v), sum(v) / len(v)) for p, v in by_part.items()},     # (max, mean) over legs, N*m
        "peak_all": float(peak.max()),
        "saturated": int((peak >= 0.999 * stall).sum()),
        "worst_leg": names[int(np.argmax(force))],
        "sag_deg": float(err.max()),
        "raised": tuple(raised),
    }


def print_one(r):
    pct = lambda t: 100 * t / r["stall"]
    print("Stand test: femur axis %.1f mm above ground, foot reach %.1f mm%s" % (
        r["height"] * 1000, r["reach"] * 1000, ", legs %s lifted (3-leg stance)" % "/".join(r["raised"]) if r["raised"] else ""))
    print("  held height : femur axis %.1f mm (target %.1f mm)" % (r["femur_axis_height"] * 1000, r["height"] * 1000))
    print("  body tilt   : %.2f deg (max over last 0.5 s)" % r["tilt_deg"])
    print("  feet down   : %d of 6" % r["feet"])
    print("  servo torque (mean |N*m| over last 0.5 s), stall = %.3f:" % r["stall"])
    for p in PARTS:
        mx, avg = r["torque"][p]
        print("    %-5s  worst leg %.3f (%2.0f%% of stall)   average %.3f (%2.0f%%)" % (p, mx, pct(mx), avg, pct(avg)))
    print("  busiest servo: %s, peak %.3f N*m (%.0f%% of stall), servos at the cap: %d of 18" % (
        r["worst_leg"], r["peak_all"], pct(r["peak_all"]), r["saturated"]))
    print("  servo sag   : largest angle error %.2f deg" % r["sag_deg"])


def view(seconds=600):
    import mujoco.viewer
    g = hexlib.GEOMETRY
    env = g["operating_envelope"]
    reach, height = env["nominal_stance_reach"]["value"], env["nominal_femur_axis_height"]["value"]
    model = load_model()
    data = mujoco.MjData(model)
    place(model, data, stand_angles(reach, height), height)
    with mujoco.viewer.launch_passive(model, data) as v:
        end = time.time() + seconds
        while v.is_running() and time.time() < end:
            t0 = time.time()
            mujoco.mj_step(model, data)
            v.sync()
            time.sleep(max(0.0, model.opt.timestep - (time.time() - t0)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--reach", type=float, help="foot reach from the femur axis, metres")
    ap.add_argument("--height", type=float, help="femur axis height above ground, metres")
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--tripod", choices=["A", "B"], help="lift this tripod group 15 mm: the other three legs carry the weight")
    ap.add_argument("--sweep", action="store_true", help="try stance reaches 15..40 mm")
    ap.add_argument("--view", action="store_true", help="open the MuJoCo window")
    ap.add_argument("--my-model", action="store_true", help="use my simple model (from geometry.yaml) instead of M1's CAD model (the default)")
    ap.add_argument("--m1-model", action="store_true", help="old name: M1's model is the default now, this changes nothing")
    a = ap.parse_args()
    if a.my_model:
        os.environ["HX_MODEL"] = "mine"
    if a.view:
        view()
        return
    model = load_model()
    raised = tuple(hexlib.GEOMETRY["tripod_groups"][a.tripod]) if a.tripod else ()
    if a.sweep:
        h = a.height
        print("%8s %12s %8s %6s | %s | %s" % ("reach", "axis height", "tilt", "feet", "femur torque worst/avg (% of stall)", "tibia worst (%)"))
        for mm in (15, 20, 22.5, 25, 27.5, 30, 35, 40):
            try:
                r = stand(mm / 1000, h, a.seconds, model, raised)
            except ValueError as e:
                print("%6.1f mm  %s" % (mm, e))
                continue
            f, t = r["torque"]["femur"], r["torque"]["tibia"]
            print("%6.1f mm %9.1f mm %6.2f %6d | %.3f / %.3f  (%3.0f%% / %3.0f%%) | %.3f (%3.0f%%)%s" % (
                mm, r["femur_axis_height"] * 1000, r["tilt_deg"], r["feet"], f[0], f[1],
                100 * f[0] / r["stall"], 100 * f[1] / r["stall"], t[0], 100 * t[0] / r["stall"],
                "   <-- servo at the cap" if r["saturated"] else ""))
        return
    print_one(stand(a.reach, a.height, a.seconds, model, raised))


if __name__ == "__main__":
    main()
