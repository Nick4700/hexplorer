#!/usr/bin/env python3
"""Demo for M4 P6: five gait parameters, each with a visible effect, changed safely.

Run (from gait/):
    python3 python/params_demo.py                 # table on the screen + build/plots/params_effect.png
    python3 python/params_demo.py --no-plot       # table only
    ./mj.sh python/params_demo.py --physics       # also measure the same settings on the MuJoCo robot (about 1 minute)

What it shows
  1. each parameter changed on its own, the effect measured on the feet (a table) and drawn (a picture);
  2. a request the legs cannot do: the manager clamps it and says why (range check + limit guard);
  3. a gait change while walking: step length and height go to 0, the gait switches with all six feet down, walking resumes.
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gait  # noqa: E402
import hexlib  # noqa: E402
import params  # noqa: E402
from params import GaitParams, ParameterManager  # noqa: E402

DT = 0.005
BASE = dict(gait="tripod", step_height=0.015, step_length=0.03, speed=0.5, body_height=0.0)
CHANGES = [("gait", "gait type", "tripod", "wave"),
           ("step_height", "step height", 0.012, 0.022),
           ("step_length", "step length", 0.02, 0.04),
           ("speed", "speed (cycles/s)", 0.3, 0.6),
           ("body_height", "body height", 0.0, -0.015)]


def settled(**changes):
    m = ParameterManager(GaitParams(**{**BASE, **changes}))
    params.settle(m)
    return m


def fmt(name, v):
    return v if name == "gait" else ("%.2f" % v if name == "speed" else "%+.0f mm" % (v * 1000) if name == "body_height" else "%.0f mm" % (v * 1000))


def effect_table():
    print("== 1. Each parameter alone: before -> after, measured on the feet over whole gait cycles")
    print("%-18s %-18s %-44s %s" % ("parameter", "change", "what you see", "measured"))
    for key, label, a, b in CHANGES:
        ra, rb = params.measure(settled(**{key: a})), params.measure(settled(**{key: b}))
        if key == "gait":
            see, meas = "legs in the air at once", "%d -> %d" % (ra["max_swing_legs"], rb["max_swing_legs"])
        elif key == "step_height":
            see, meas = "how high the foot lifts", "%.1f -> %.1f mm" % (ra["max_lift"] * 1000, rb["max_lift"] * 1000)
        elif key == "step_length":
            see, meas = "stride; body speed (mm/s)", "%.0f -> %.0f mm; %.0f -> %.0f" % (
                ra["stride"] * 1000, rb["stride"] * 1000, ra["body_speed"] * 1000, rb["body_speed"] * 1000)
        elif key == "speed":
            see, meas = "gait cycles per second; body speed", "%.2f -> %.2f Hz; %.0f -> %.0f mm/s" % (
                ra["cycle_hz"], rb["cycle_hz"], ra["body_speed"] * 1000, rb["body_speed"] * 1000)
        else:
            see, meas = "feet sit lower/higher on the body", "stance z %.1f -> %.1f mm" % (ra["stance_z"] * 1000, rb["stance_z"] * 1000)
        print("%-18s %-18s %-44s %s" % (label, "%s -> %s" % (fmt(key, a), fmt(key, b)), see, meas))


def guard_demo():
    print("\n== 2. A request the legs cannot do (protocol rule 5: the robot clamps what it cannot do)")
    m = settled()
    asks = dict(step_height=0.06, step_length=0.2, speed=3.0, body_height=-0.05)
    print("asked : " + ", ".join("%s=%s" % (k, fmt(k, v)) for k, v in asks.items()))
    for n in m.request(**asks):
        print("  note: " + n)
    t = m.target
    print("taken : step_height=%s step_length=%s speed=%s body_height=%s" % (
        fmt("step_height", t.step_height), fmt("step_length", t.step_length), fmt("speed", t.speed), fmt("body_height", t.body_height)))
    print("ripple (a target, not built): " + m.request(gait="ripple")[0])


def gait_switch_demo():
    print("\n== 3. Changing the gait type while walking (only at rest, all six feet down)")
    m = settled()
    m.request(gait="wave")
    t, state, rows = 0.0, "walking tripod", []
    while not m.settled and t < 20:
        before = m.gait
        states = m.step(DT)
        t += DT
        lift = max(m.H.values())
        label = "walking %s" % before if lift > 0 or m.L[hexlib.LEG_ORDER[0]] > 0 else "standing still"
        if label != state:
            rows.append((t, label, sum(s.swing for s in states)))
            state = label
        if m.gait != before:
            rows.append((t, "gait switched to %s (step length and height are 0: all feet down)" % m.gait, 0))
    print("  start: walking tripod")
    for t, what, _ in rows:
        print("  t=%5.2f s  %s" % (t, what))
    print("  settled after %.1f s: gait %s, up to %d legs in the air" % (t, m.gait, params.measure(m)["max_swing_legs"]))


def plot(out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    def log_leg(m, seconds, leg="ML", change_at=None, change=None):
        ts, xs, zs, sw = [], [], [], []
        for k in range(int(seconds / DT)):
            if change_at is not None and k == int(change_at / DT):
                m.request(**change)
            s = next(s for s in m.step(DT) if s.name == leg)
            ts.append(k * DT)
            nx, ny, _ = hexlib.nominal_foot(leg, m.femur)
            fx, fy = hexlib.forward_dir_in_leg_frame(leg)                  # the middle legs point sideways: project on "forward"
            xs.append(((s.foot_leg[0] - nx) * fx + (s.foot_leg[1] - ny) * fy) * 1000)
            zs.append(s.foot_leg[2] * 1000)
            sw.append(s.swing)
        return ts, xs, zs, sw

    fig, ax = plt.subplots(2, 3, figsize=(15, 8))
    colors = ("#1f6f8b", "#d1495b")
    # 1. gait type: which feet are in the air (bars)
    for row, g in enumerate(("tripod", "wave")):
        m = settled(gait=g)
        for i, name in enumerate(hexlib.LEG_ORDER):
            on = []
            for k in range(int(2.0 / m.target.speed / DT)):
                st = m.step(DT)
                on.append(next(s for s in st if s.name == name).swing)
            runs, start = [], None
            for k, v in enumerate(on + [False]):
                if v and start is None:
                    start = k
                if not v and start is not None:
                    runs.append((start * DT, (k - start) * DT)); start = None
            ax[0][0].broken_barh(runs, (row * 7 + i, 0.8), facecolors=colors[row])
    ax[0][0].set_yticks([i + 0.4 for i in range(6)] + [7 + i + 0.4 for i in range(6)])
    ax[0][0].set_yticklabels(list(hexlib.LEG_ORDER) * 2)
    ax[0][0].set_title("1. gait: tripod (blue, 3 legs up) vs wave (red, 1 leg up)")
    ax[0][0].set_xlabel("s (bar = foot in the air)")
    # 2. step height, 3. step length: the ML foot over a cycle
    for col, (key, a, b, title) in enumerate((("step_height", 0.012, 0.022, "2. step height: foot lift (mm)"),
                                              ("step_length", 0.02, 0.04, "3. step length: foot travel from its standing point (mm)"))):
        for c, v in zip(colors, (a, b)):
            m = settled(**{key: v})
            ts, xs, zs, _ = log_leg(m, 2.0 / m.target.speed)
            ax[0][1 + col].plot(ts, zs if key == "step_height" else xs, color=c, label="%s = %s" % (key, fmt(key, v)))
        ax[0][1 + col].set_title(title); ax[0][1 + col].legend(); ax[0][1 + col].set_xlabel("s")
    # 4. speed: swing flag over time
    for off, (c, v) in enumerate(zip(colors, (0.3, 0.6))):
        m = settled(speed=v)
        ts, _, _, sw = log_leg(m, 8.0)
        ax[1][0].fill_between(ts, off * 1.2, [off * 1.2 + 1.0 * s for s in sw], step="post", color=c, label="speed %.1f cycles/s" % v)
    ax[1][0].set_title("4. speed: how often the foot swings (ML)"); ax[1][0].set_yticks([]); ax[1][0].legend(); ax[1][0].set_xlabel("s")
    # 5. body height: change at t = 2 s, the body sinks at a limited rate
    m = settled()
    ts, _, zs, sw = log_leg(m, 6.0, change_at=2.0, change=dict(body_height=-0.015))
    ax[1][1].plot(ts, zs, color=colors[0]); ax[1][1].axvline(2.0, color="grey", ls=":")
    ax[1][1].set_title("5. body -15 mm at t = 2 s (limited rate 80 mm/s): foot z (mm)"); ax[1][1].set_xlabel("s")
    # 6. what a bad request turns into
    m = settled()
    notes = m.request(step_height=0.06, step_length=0.2, speed=3.0, body_height=-0.05)
    notes += [n for n in m.request(gait="ripple") if n not in notes]
    ax[1][2].axis("off")
    ax[1][2].text(0, 1, "6. range check and limit guard\nasked: step height 60 mm, step length 200 mm,\nspeed 3.0, body height -50 mm, gait ripple\n\n" +
                  "\n".join("- " + n for n in notes), va="top", fontsize=8, wrap=True)
    fig.suptitle("M4 P6: five gait parameters, each with a visible effect")
    fig.tight_layout()
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=110)
    print("\nsaved", out)


def physics():
    import mujoco_walk
    print("\n== 4. The same settings on the MuJoCo robot (gravity, friction, servo torque limits)")
    print("%-26s %-10s %-26s %s" % ("setting", "gait", "measured speed (mm/s)", "gait maths predicts"))
    runs = [("baseline", {}), ("speed 0.3", dict(speed=0.3)), ("speed 0.6", dict(speed=0.6)),
            ("step length 20 mm", dict(step_length=0.02)), ("step length 40 mm", dict(step_length=0.04)),
            ("wave", dict(gait_name="wave", speed=0.7)), ("step height 10 mm", dict(step_height=0.01)),
            ("step height 20 mm", dict(step_height=0.02)), ("body height -15 mm", dict(femur_height=params.femur_height_for(-0.015, params.load_ranges())))]
    for label, kw in runs:
        base = dict(gait_name="tripod", step_length=0.03, step_height=0.015, speed=0.5)
        base.update(kw)
        r = mujoco_walk.walk(10.0, **base)
        extra = "" if label != "body height -15 mm" else "   body z %.1f to %.1f mm" % (r["z_min"] * 1000, r["z_max"] * 1000)
        print("%-26s %-10s %-26.1f %.1f%s" % (label, r["gait"], r["speed"] * 1000, r["predicted"] * 1000, extra))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--no-plot", action="store_true")
    ap.add_argument("--physics", action="store_true", help="also run the MuJoCo robot (needs mujoco, use ./mj.sh)")
    ap.add_argument("--out", default=str(hexlib.ROOT / "build" / "plots" / "params_effect.png"))
    a = ap.parse_args()
    effect_table()
    guard_demo()
    gait_switch_demo()
    if not a.no_plot:
        plot(a.out)
    if a.physics:
        physics()


if __name__ == "__main__":
    main()
