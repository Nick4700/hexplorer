"""CANCELLED: self-righting was dropped by the team (stronger servos cost too much). Kept as a record only.

Experiment (not a finished feature): can the robot roll itself back onto its feet from lying on its side?

The robot starts rolled 90 degrees with its right legs under it. The right legs push to a fixed pose, the left
legs fold to a fixed pose (96 combinations tried, open loop). Result: it never gets below 90 degrees of tilt; the
strong pushes throw it over onto its back (176 degrees). So a simple open-loop push does not self-right.
A real answer needs a planned multi-step motion, a torque check and probably more servo torque.

  ./mj.sh python/mujoco_selfright_try.py        (about 1 minute)
"""
import sys, math, itertools; sys.path.insert(0, __import__('os').path.dirname(__import__('os').path.abspath(__file__)))
import numpy as np, mujoco, mujoco_stand, hexlib
model = mujoco_stand.load_model()
RIGHT = ("FR","MR","RR"); LEFT = ("FL","ML","RL")
def attempt(push, fold, seconds=8.0, roll=90.0):
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    a = math.radians(roll)/2
    data.qpos[:7] = [0, 0, 0.12, math.cos(a), math.sin(a), 0, 0]
    def setq(leg_set, q):
        for leg in leg_set:
            for part, v in zip(mujoco_stand.PARTS, q):
                jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "%s_%s" % (leg, part))
                aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "%s_%s" % (leg, part))
                data.ctrl[aid] = v
    best = 999; t = 0
    setq(RIGHT, (0,0.2,-0.4)); setq(LEFT, (0,0.2,-0.4))
    for i in range(int(seconds/model.opt.timestep)):
        t = data.time
        if t > 0.5:
            s = min(1.0, (t-0.5)/2.0)
            q_push = tuple(np.array((0,0.2,-0.4))*(1-s) + np.array(push)*s)
            q_fold = tuple(np.array((0,0.2,-0.4))*(1-s) + np.array(fold)*s)
            setq(RIGHT, q_push); setq(LEFT, q_fold)
        mujoco.mj_step(model, data)
        if i % 50 == 0:
            R = data.xmat[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "torso")].reshape(3,3)
            tilt = math.degrees(math.acos(max(-1,min(1,R[2,2]))))
            best = min(best, tilt)
    return tilt, best
res = []
for fp in (-0.5, 0.0, 0.5, 1.0):
    for tp in (-0.5, 0.0, 0.5, 0.87):
        for ff in (-0.6, 0.5, 1.0):
            tf = (-1.0, 0.0, 0.8)
            for tfv in (tf[0], tf[2]):
                end, best = attempt((0, fp, tp), (0, ff, tfv))
                res.append((best, end, fp, tp, ff, tfv))
res.sort()
for r in res[:6]: print("min tilt %.0f, final tilt %.0f | push femur %.1f tibia %.1f | fold femur %.1f tibia %.1f" % r)
