"""
Hexplorer MuJoCo demo (M1 geometry package, v0): stand, or walk with a simple tripod gait driven by the
Python reference IK. A starting point for M4 (gait tuning) and M5 (virtual robot), not a finished gait.
The CSV also logs the 7 simulated ToF distances (M3).

  python3 demo_mujoco.py                       # walk forward, opens the MuJoCo viewer
  python3 demo_mujoco.py --mode stand
  python3 demo_mujoco.py --turn 0.3            # walk while turning (rad/s)
  python3 demo_mujoco.py --headless --plot run.png --csv run.csv --duration 8

Everything is controlled through the 18 position actuators (ctrl = joint angle targets in the
convention of info/02_FRAMES_AND_CONVENTIONS.md) - the same 18 angles the motion library hands to
M2's hardware layer on the robot.
"""
import argparse, math, os, sys, time
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from hexplorer_kinematics import Hexapod, LEGS, IKError

JOINTS = ("coxa", "femur", "tibia")


def rotz(v, a):
    c, s = math.cos(a), math.sin(a)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]])


class TripodGait:
    """Feet move in the body frame. Group A swings during the first half of each cycle, group B during the second."""

    def __init__(self, hx, period=1.0, step=0.024, lift=0.015, height=None, reach=None, turn=0.0):
        self.hx, self.T, self.step, self.lift, self.turn = hx, period, step, lift, turn
        self.neutral = {leg: hx.neutral_foot(leg, height, reach) for leg in LEGS}
        self.group = {leg: (0 if leg in hx.p["tripod_groups"]["A"] else 1) for leg in LEGS}

    def foot_targets(self, t, gain=1.0):
        out = {}
        yaw_step = self.turn * self.T / 2.0          # body yaw per half cycle
        for leg in LEGS:
            ph = ((t / self.T) - 0.5 * self.group[leg]) % 1.0
            if ph < 0.5:                             # swing: -1 -> +1, foot lifted
                s = ph / 0.5; u = -math.cos(math.pi * s); z = self.lift * math.sin(math.pi * s)
            else:                                    # stance: +1 -> -1, foot on the ground
                s = (ph - 0.5) / 0.5; u = 1 - 2 * s; z = 0.0
            p = rotz(self.neutral[leg], gain * u * yaw_step / 2.0)
            p = p + np.array([gain * u * self.step / 2.0, 0.0, gain * z])
            out[leg] = p
        return out


def set_targets(model, data, hx, feet):
    for leg, p in feet.items():
        q = hx.leg_ik(leg, p)
        for j, v in zip(JOINTS, q):
            data.ctrl[model.actuator(f"{leg}_{j}").id] = v


def run(args):
    model = mujoco.MjModel.from_xml_path(args.model)
    data = mujoco.MjData(model)
    hx = Hexapod()
    mujoco.mj_resetDataKeyframe(model, data, model.key("stand").id)
    gait = TripodGait(hx, args.period, args.step, args.lift, turn=args.turn)
    ctrl_dt, next_ctrl, log = 0.01, 0.0, []
    tof_names = [model.sensor(i).name for i in range(model.nsensor) if model.sensor(i).name.startswith("tof")]
    viewer = None
    if not args.headless:
        from mujoco import viewer as mj_viewer
        viewer = mj_viewer.launch_passive(model, data)
    t0 = time.time()
    while data.time < args.duration:
        if data.time >= next_ctrl:
            next_ctrl += ctrl_dt
            if args.mode == "walk":
                gain = min(1.0, max(0.0, (data.time - 0.5) / 1.0))      # settle 0.5 s, ramp in over 1 s
                try:
                    set_targets(model, data, hx, gait.foot_targets(data.time, gain))
                except IKError as e:
                    print(f"t={data.time:.2f}s IK: {e}"); break
            row = [data.time, *data.qpos[:3], *data.sensor("torso_quat").data]
            row += [data.sensor(f"{l}_{j}_torque").data[0] for l in LEGS for j in JOINTS]
            row += [float(data.sensor(f"{l}_contact").data[0] > 0) for l in LEGS]
            row += [data.sensor(n).data[0] for n in tof_names]
            log.append(row)
        mujoco.mj_step(model, data)
        if viewer is not None:
            if not viewer.is_running():
                break
            viewer.sync()
            lag = data.time - (time.time() - t0)
            if lag > 0:
                time.sleep(lag)
    log = np.array(log)
    tq = log[:, 8:26]
    dist = log[-1, 1] - log[0, 1]
    print(f"simulated {log[-1,0]:.1f} s | torso moved x {dist*1000:.0f} mm, y {(log[-1,2]-log[0,2])*1000:.0f} mm, "
          f"height {log[-1,3]*1000:.1f} mm | peak |torque| coxa {np.abs(tq[:,0::3]).max():.3f} femur {np.abs(tq[:,1::3]).max():.3f} "
          f"tibia {np.abs(tq[:,2::3]).max():.3f} N*m (servo limit {hx.p['servo']['stall_torque']['value']})")
    if args.csv:
        hdr = ["t", "x", "y", "z", "qw", "qx", "qy", "qz"] + [f"{l}_{j}_torque" for l in LEGS for j in JOINTS] + [f"{l}_contact" for l in LEGS] + tof_names
        np.savetxt(args.csv, log, delimiter=",", header=",".join(hdr), comments="")
    if args.plot:
        plot(log, hx, args.plot)
    return log


def plot(log, hx, path):
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    lim = hx.p["servo"]["stall_torque"]["value"]
    t = log[:, 0]
    fig, ax = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
    ax[0].plot(t, (log[:, 1] - log[0, 1]) * 1000, label="forward x"); ax[0].plot(t, log[:, 3] * 1000, label="body height (origin)")
    ax[0].set_ylabel("mm"); ax[0].legend(); ax[0].set_title("Torso")
    for i, l in enumerate(LEGS):
        ax[1].plot(t, log[:, 8 + 3 * i + 1], label=f"{l} femur")
    ax[1].axhline(lim, ls="--", c="k", lw=1); ax[1].axhline(-lim, ls="--", c="k", lw=1)
    ax[1].set_ylabel("N*m"); ax[1].set_title("Femur servo torque (dashed = stall)"); ax[1].legend(ncol=6, fontsize=8)
    for i, l in enumerate(LEGS):
        ax[2].plot(t, log[:, 26 + i] * 0.8 + i, drawstyle="steps-post")
    ax[2].set_yticks(range(6)); ax[2].set_yticklabels(LEGS); ax[2].set_title("Foot contact"); ax[2].set_xlabel("s")
    plt.tight_layout(); plt.savefig(path, dpi=90); print("plot ->", path)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default=os.path.join(HERE, "..", "models", "hexplorer.xml"))
    ap.add_argument("--mode", choices=("walk", "stand"), default="walk")
    ap.add_argument("--duration", type=float, default=10.0)
    ap.add_argument("--period", type=float, default=1.0, help="gait cycle time, s")
    ap.add_argument("--step", type=float, default=0.024, help="foot travel during one stance phase, m (body speed = 2*step/period)")
    ap.add_argument("--lift", type=float, default=0.015, help="foot lift, m")
    ap.add_argument("--turn", type=float, default=0.0, help="yaw rate, rad/s")
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--plot"); ap.add_argument("--csv")
    run(ap.parse_args())
