#!/usr/bin/env python3
"""Demo 2: step cycle of one foot, and the joint angles that produce it.

Run:  python3 python/step_cycle_plot.py [--leg ML] [--step-length 0.04] [--step-height 0.03] [--no-show]
"""
import argparse
import math
import sys
from pathlib import Path

import matplotlib

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hexlib  # noqa: E402
from gait_path import foot_target  # noqa: E402


def main():
    _, d_length = hexlib.gait_defaults()
    # The config default (30 mm) pushes the femur past its limit from the standing pose, see STATUS.md.
    # 15 mm is the largest step height tested that stays inside all limits with the 5 deg margin.
    d_height = 0.015
    ap = argparse.ArgumentParser()
    ap.add_argument("--leg", default="ML", choices=hexlib.LEG_ORDER)
    ap.add_argument("--step-length", type=float, default=d_length, help="metres (default from config)")
    ap.add_argument("--step-height", type=float, default=d_height, help="metres (default 0.015)")
    ap.add_argument("--no-show", action="store_true", help="only save the PNG")
    ap.add_argument("--out", default=None, help="PNG path (default build/plots/step_cycle_<leg>.png)")
    a = ap.parse_args()
    if a.no_show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    leg = hexlib.leg_index(a.leg)
    n = 200
    phase, along, height, swing = [], [], [], []
    q1, q2, q3, status = [], [], [], []
    x0, y0, z0 = hexlib.nominal_foot(a.leg)
    dx, dy = hexlib.forward_dir_in_leg_frame(a.leg)
    unreachable = 0
    for i in range(n):
        ph = i / n
        x, y, z, sw = foot_target(a.leg, ph, a.step_length, a.step_height)
        q = hexlib.ik(leg, x, y, z)
        if q is None:
            unreachable += 1
            continue
        phase.append(ph)
        along.append((x - x0) * dx + (y - y0) * dy)  # distance along forward, from standing spot
        height.append(z - z0)
        swing.append(sw)
        q1.append(math.degrees(q[0]))
        q2.append(math.degrees(q[1]))
        q3.append(math.degrees(q[2]))
        status.append(hexlib.check_limits(q))

    bad = [i for i, s in enumerate(status) if s != 0]
    fig, ax = plt.subplots(1, 2, figsize=(13, 5))
    fig.suptitle("Step cycle, leg %s: step length %.0f mm, step height %.0f mm, tripod timing (50%% on ground)"
                 % (a.leg, a.step_length * 1000, a.step_height * 1000))

    # left: foot path seen from the side (forward is to the right)
    a0 = ax[0]
    st = [i for i in range(len(phase)) if not swing[i]]
    sw = [i for i in range(len(phase)) if swing[i]]
    a0.plot([along[i] * 1000 for i in st], [height[i] * 1000 for i in st], ".", color="tab:blue", label="stance (on ground)")
    a0.plot([along[i] * 1000 for i in sw], [height[i] * 1000 for i in sw], ".", color="tab:orange", label="swing (in the air)")
    a0.set_xlabel("distance along walking direction (mm), forward ->")
    a0.set_ylabel("foot height above ground (mm)")
    a0.set_title("Foot path, side view (the body moves forward)")
    a0.set_aspect("equal")
    a0.grid(alpha=0.3)
    a0.legend(loc="upper right")

    # right: joint angles over the cycle
    a1 = ax[1]
    a1.axvspan(0, 0.5, color="tab:blue", alpha=0.08)
    a1.axvspan(0.5, 1, color="tab:orange", alpha=0.08)
    a1.plot(phase, q1, label="coxa q1")
    a1.plot(phase, q2, label="femur q2")
    a1.plot(phase, q3, label="tibia q3")
    if bad:
        a1.plot([phase[i] for i in bad], [q2[i] for i in bad], "rx", label="outside limits (5 deg margin)")
    a1.set_xlabel("gait phase (0 to 1)")
    a1.set_ylabel("joint angle (deg)")
    a1.set_title("Joint angles; blue = stance, orange = swing")
    a1.grid(alpha=0.3)
    a1.legend(loc="best", fontsize=8)
    fig.tight_layout()

    out = Path(a.out) if a.out else hexlib.ROOT / "build" / "plots" / ("step_cycle_%s.png" % a.leg)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=130)

    print("leg %s: %d points, %d unreachable, %d outside limits" % (a.leg, n, unreachable, len(bad)))
    print("coxa  %6.1f .. %6.1f deg" % (min(q1), max(q1)))
    print("femur %6.1f .. %6.1f deg" % (min(q2), max(q2)))
    print("tibia %6.1f .. %6.1f deg" % (min(q3), max(q3)))
    if bad:
        names = sorted({hexlib.LIMIT_NAMES[status[i]] for i in bad})
        print("limit problem in: " + ", ".join(names))
    print("saved " + str(out))
    if not a.no_show:
        plt.show()


if __name__ == "__main__":
    main()
