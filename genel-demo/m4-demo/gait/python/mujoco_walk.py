#!/usr/bin/env python3
"""MuJoCo step 3: walk. The gait's joint angles (gait.py, same code as demo 3) become servo targets.

Control runs at 50 Hz like the robot's motion core; the physics steps at 500 Hz. The body starts standing,
holds for 0.5 s, then the step length and height ramp up over the first gait cycle.

Run (./mj.sh sets up MuJoCo):
  ./mj.sh python/mujoco_walk.py                       # tripod, defaults of demo 3, 12 s
  ./mj.sh python/mujoco_walk.py --gait wave
  ./mj.sh python/mujoco_walk.py --friction 0.4        # bare PLA floor instead of rubber feet
  ./mj.sh python/mujoco_walk.py --gif build/plots/walk.gif
  ./mj.sh python/mujoco_walk.py --view                # watch in the MuJoCo window
"""
import argparse
import math
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gait  # noqa: E402
import hexlib  # noqa: E402
import mujoco  # noqa: E402
import mujoco_stand  # noqa: E402
import numpy as np  # noqa: E402

HOLD_S = 0.5          # stand still first
CONTROL_DT = 0.02     # 50 Hz


class Walker:
    def __init__(self, gait_name="tripod", step_length=0.04, step_height=0.015, speed=0.5,
                 femur_height=None, friction=None, model=None, yaw_step=0.0, step=None, walls=None):
        env = hexlib.GEOMETRY["operating_envelope"]
        self.gait, self.L, self.H, self.freq = gait_name, step_length, step_height, speed
        self.yaw_step = yaw_step   # body rotation per step in rad (+ = turn left)
        self.height = env["nominal_femur_axis_height"]["value"] if femur_height is None else femur_height
        self.model = model or mujoco_stand.load_model(step=step, walls=walls)   # step = (x_start, height) of a wide step in the way; walls = segments (x1, y1, x2, y2)
        if friction is not None:   # sliding friction of the floor and every robot collision geom
            self.model.geom_friction[:, 0] = friction
        self.data = mujoco.MjData(self.model)
        mujoco_stand.place(self.model, self.data, mujoco_stand.stand_angles(
            env["nominal_stance_reach"]["value"], self.height), self.height)
        self.act = {(leg, p): mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "%s_%s" % (leg, p))
                    for leg in hexlib.LEG_ORDER for p in mujoco_stand.PARTS}
        self.torso = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "torso")
        self.phase = 0.0
        self.t = 0.0
        self.target = None   # optional (step_length, yaw_step): the gait eases to it within one cycle (used by maze_walk.py)
        self.bad_poses = 0
        # walls: ids of the wall geoms; wall_contacts counts physics steps in which any robot part touched a wall
        self.wall_ids = {mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "wall_%d" % i) for i in range(len(walls or ()))}
        self.wall_contacts = 0
        self.touched = set()      # names of the robot geoms that touched a wall
        self.steps_per_control = int(round(CONTROL_DT / self.model.opt.timestep))

    def control(self):
        """One 50 Hz control tick: new servo targets from the gait."""
        walk_t = self.t - HOLD_S
        if self.target is not None and walk_t >= 0:
            # ease step length and turn per step toward the command: the full 40 mm change takes one gait cycle
            k = CONTROL_DT * self.freq
            self.L += max(-0.04 * k, min(0.04 * k, self.target[0] - self.L))
            self.yaw_step += max(-math.radians(20) * k, min(math.radians(20) * k, self.target[1] - self.yaw_step))
        if walk_t >= 0:
            self.phase = (self.phase + self.freq * CONTROL_DT) % 1.0
            ramp = 1.0 if self.target is not None else min(1.0, walk_t * self.freq)   # one gait cycle to reach full step length and height
        else:
            ramp = 0.0
        for st in gait.leg_states(self.phase, self.gait, self.L * ramp, self.H * ramp, self.height,
                                     self.yaw_step * ramp):
            if st.q is None:
                continue
            if st.status != 0:
                self.bad_poses += 1
            for p, a in zip(mujoco_stand.PARTS, st.q):
                self.data.ctrl[self.act[(st.name, p)]] = a

    def tick(self):
        self.control()
        for _ in range(self.steps_per_control):
            mujoco.mj_step(self.model, self.data)
            if self.wall_ids:
                self._check_walls()
        self.t += CONTROL_DT

    def _check_walls(self):
        for c in self.data.contact[:self.data.ncon]:
            if c.geom1 in self.wall_ids or c.geom2 in self.wall_ids:
                self.wall_contacts += 1
                other = c.geom2 if c.geom1 in self.wall_ids else c.geom1
                self.touched.add(mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, other) or "geom%d" % other)

    def pose(self):
        R = self.data.xmat[self.torso].reshape(3, 3)
        x, y, z = self.data.xpos[self.torso]
        yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2]))))
        return x, y, z, yaw, tilt


def walk(seconds=12.0, recorder=None, **kw):
    w = Walker(**kw)
    stall = hexlib.GEOMETRY["servo"]["stall_torque"]["value"]
    ctl = 0
    log = []
    forces = []
    fell = None
    while w.t < seconds:
        w.tick()
        ctl += 1
        x, y, z, yaw, tilt = w.pose()
        log.append((w.t, x, y, z, yaw, tilt))
        forces.append(np.abs(w.data.actuator_force.copy()))
        if recorder and ctl % recorder["every"] == 0:
            recorder["frame"](w)
        if not np.all(np.isfinite(w.data.qpos)):
            raise RuntimeError("simulation blew up")
        if tilt > 45.0 and fell is None:
            fell = w.t
    log = np.array(log)
    forces = np.array(forces)
    # measure after the ramp has finished and the first cycle has settled: from t0 to the end, whole cycles only
    cycle = 1.0 / w.freq
    t0 = HOLD_S + 1.5 * cycle
    n_cycles = int((seconds - t0) / cycle)
    t1 = t0 + n_cycles * cycle
    i0, i1 = np.searchsorted(log[:, 0], t0), np.searchsorted(log[:, 0], t1)
    seg = log[i0:i1] if n_cycles >= 1 and i1 > i0 else log[len(log) // 2:]
    span = seg[-1, 0] - seg[0, 0]
    dist = float(np.hypot(seg[-1, 1] - seg[0, 1], seg[-1, 2] - seg[0, 2]))
    along = float((seg[-1, 1] - seg[0, 1]) * math.cos(math.radians(seg[0, 4])) + (seg[-1, 2] - seg[0, 2]) * math.sin(math.radians(seg[0, 4])))
    predicted = gait.body_speed(w.gait, w.L, w.freq)
    fseg = forces[i0:i1] if n_cycles >= 1 and i1 > i0 else forces[len(forces) // 2:]
    names = [mujoco.mj_id2name(w.model, mujoco.mjtObj.mjOBJ_ACTUATOR, i) for i in range(w.model.nu)]
    femur = [i for i, n in enumerate(names) if n.endswith("_femur")]
    tibia = [i for i, n in enumerate(names) if n.endswith("_tibia")]
    return {
        "gait": w.gait, "L": w.L, "H": w.H, "freq": w.freq, "seconds": seconds, "window": span,
        "speed": along / span if span else 0.0, "predicted": predicted,
        "lateral": float((seg[-1, 1] - seg[0, 1]) * -math.sin(math.radians(seg[0, 4])) + (seg[-1, 2] - seg[0, 2]) * math.cos(math.radians(seg[0, 4]))),
        "yaw_change": float((seg[-1, 4] - seg[0, 4] + 180.0) % 360.0 - 180.0),
        "yaw_rate": float(((seg[-1, 4] - seg[0, 4] + 180.0) % 360.0 - 180.0) / span) if span else 0.0,
        "yaw_predicted": math.degrees(w.yaw_step) * w.freq / gait.gait_timing(w.gait)[1],
        "tilt_max": float(seg[:, 5].max()), "z_min": float(seg[:, 3].min()), "z_max": float(seg[:, 3].max()),
        "femur_peak": float(fseg[:, femur].max()), "femur_mean": float(fseg[:, femur].mean()),
        "tibia_peak": float(fseg[:, tibia].max()), "stall": stall,
        "capped": float((fseg >= 0.999 * stall).any(axis=1).mean()),
        "bad_poses": w.bad_poses, "fell": fell, "total_x": float(log[-1, 1]), "total_y": float(log[-1, 2]),
    }


def report(r):
    body = hexlib.GEOMETRY["body"]["length_x"]
    print("MuJoCo walk: %s gait, step %.0f mm x height %.0f mm, %.2f cycles/s, %.0f s simulated" % (
        r["gait"], r["L"] * 1000, r["H"] * 1000, r["freq"], r["seconds"]))
    if r["fell"] is not None:
        print("  FELL OVER at t = %.1f s (tilt above 45 deg)" % r["fell"])
    print("  measured over %.1f s of steady walking:" % r["window"])
    ratio = r["speed"] / r["predicted"] if r["predicted"] else 0.0
    print("  forward speed : %.1f mm/s = %.2f body lengths/s   (gait maths predicts %.1f mm/s -> %.0f%% of it)" % (
        r["speed"] * 1000, r["speed"] / body, r["predicted"] * 1000, ratio * 100))
    print("  sideways drift: %+.1f mm, turning: %+.1f deg" % (r["lateral"] * 1000, r["yaw_change"]))
    if r["yaw_predicted"]:
        print("  turn rate     : %+.1f deg/s   (gait maths predicts %+.1f deg/s)" % (r["yaw_rate"], r["yaw_predicted"]))
    print("  body          : tilt up to %.1f deg, height %.1f to %.1f mm (femur axis %.1f to %.1f mm)" % (
        r["tilt_max"], r["z_min"] * 1000, r["z_max"] * 1000,
        (r["z_min"] + hexlib.GEOMETRY["leg_chain"]["femur_axis_offset_z"]["value"]) * 1000,
        (r["z_max"] + hexlib.GEOMETRY["leg_chain"]["femur_axis_offset_z"]["value"]) * 1000))
    print("  servo torque  : femur peak %.3f N*m (%.0f%% of stall %.3f), femur mean %.3f, tibia peak %.3f (%.0f%%)" % (
        r["femur_peak"], 100 * r["femur_peak"] / r["stall"], r["stall"], r["femur_mean"], r["tibia_peak"], 100 * r["tibia_peak"] / r["stall"]))
    print("  servos at the torque cap: %.0f%% of the time; commands outside the yaml limits: %d" % (100 * r["capped"], r["bad_poses"]))


def make_gif(path, seconds, kw, fps=20):
    import PIL.Image
    model = mujoco_stand.load_model()
    renderer = mujoco.Renderer(model, 480, 640)
    cam = mujoco.MjvCamera()
    cam.distance, cam.azimuth, cam.elevation = 0.5, 150, -25
    frames = []

    def grab(w):
        cam.lookat[:] = w.data.xpos[w.torso]
        renderer.update_scene(w.data, cam)
        frames.append(PIL.Image.fromarray(renderer.render()))
    every = max(1, int(round(1.0 / (fps * CONTROL_DT))))
    r = walk(seconds, recorder={"every": every, "frame": grab}, model=model, **kw)
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    frames[0].save(path, save_all=True, append_images=frames[1:], duration=int(1000 / fps), loop=0)
    print("saved %s (%d frames)" % (path, len(frames)))
    return r


def view(kw, seconds=600):
    import mujoco.viewer
    w = Walker(**kw)
    with mujoco.viewer.launch_passive(w.model, w.data) as v:
        end = time.time() + seconds
        while v.is_running() and time.time() < end:
            t0 = time.time()
            w.control()
            for _ in range(w.steps_per_control):
                mujoco.mj_step(w.model, w.data)
                v.cam.lookat[:] = w.data.xpos[w.torso]
            w.t += CONTROL_DT
            v.sync()
            time.sleep(max(0.0, CONTROL_DT - (time.time() - t0)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gait", choices=gait.GAIT_NAMES, default="tripod")
    ap.add_argument("--step-length", type=float, default=0.04, help="metres")
    ap.add_argument("--step-height", type=float, default=0.015, help="metres")
    ap.add_argument("--speed", type=float, default=0.5, help="gait cycles per second")
    ap.add_argument("--body-height", type=float, help="femur axis height in metres")
    ap.add_argument("--friction", type=float, help="sliding friction (yaml: 0.8 rubber feet; bare PLA about 0.3-0.5)")
    ap.add_argument("--seconds", type=float, default=12.0)
    ap.add_argument("--gif", metavar="GIF", help="also save a GIF of the walk")
    ap.add_argument("--turn", type=float, default=0.0, help="body rotation per step in degrees (+ = left)")
    ap.add_argument("--step-up", type=float, metavar="MM", help="put a wide step of this height (mm) 0.14 m in front of the robot")
    ap.add_argument("--view", action="store_true")
    ap.add_argument("--my-model", action="store_true", help="use my simple model (from geometry.yaml) instead of M1's CAD model (the default)")
    ap.add_argument("--m1-model", action="store_true", help="old name: M1's model is the default now, this changes nothing")
    a = ap.parse_args()
    if a.my_model:
        os.environ["HX_MODEL"] = "mine"
    kw = dict(gait_name=a.gait, step_length=a.step_length, step_height=a.step_height, speed=a.speed,
              femur_height=a.body_height, friction=a.friction, yaw_step=math.radians(a.turn),
              step=(0.14, a.step_up / 1000.0) if a.step_up else None)
    if a.view:
        view(kw)
        return
    r = make_gif(a.gif, a.seconds, kw) if a.gif else walk(a.seconds, **kw)
    report(r)


if __name__ == "__main__":
    main()
