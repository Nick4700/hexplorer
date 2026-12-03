#!/usr/bin/env python3
"""Demo 3: tripod and wave gait animation with 5 live parameters.

Run:
  python3 python/gait_animation.py                      # window with sliders
  python3 python/gait_animation.py --snapshot 1.0 out.png   # one picture at t = 1.0 s, no window
  python3 python/gait_animation.py --gif out.gif        # save 4 s as a GIF, no window

Top view of the robot. The body stays in the middle and walks to the right (+x, forward); the grey dots are
the ground moving backward. Blue foot = on the ground, orange = in the air, red = the pose breaks a limit.
"""
import argparse
import sys
from pathlib import Path

import matplotlib

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hexlib  # noqa: E402
import gait  # noqa: E402
import yaml  # noqa: E402

BLUE, ORANGE, RED = "tab:blue", "tab:orange", "tab:red"
COLORS = {"ok_stance": BLUE, "ok_swing": ORANGE, "bad": RED}


def load_params():
    """Slider ranges. speed and step length come from the repo config (read only)."""
    with open(hexplorer_config(), encoding="utf-8") as f:
        c = yaml.safe_load(f)
    env = hexlib.GEOMETRY["operating_envelope"]
    h_lo, h_hi = env["femur_axis_height_range"]["value"]
    return {
        "step_length": (c["step_length"]["min"], c["step_length"]["max"], c["step_length"]["default"]),
        "speed": (c["speed"]["min"], c["speed"]["max"], c["speed"]["default"]),
        # Step height: 30 mm is the config default but breaks limits from the standing pose, so default 15 mm.
        # The slider still goes to 30 mm so you can see the red warning.
        "step_height": (0.005, 0.030, 0.015),
        # Config body_height (-50..+30 mm offset) is from the old design; use the yaml's femur height range.
        "femur_height": (h_lo, h_hi, env["nominal_femur_axis_height"]["value"]),
    }


def hexplorer_config():
    return hexlib.ROOT.parent / "config" / "gait_params.yaml"


class Model:
    """The 5 live parameters plus the running clock."""

    def __init__(self, params):
        self.gait = "tripod"
        self.step_length = params["step_length"][2]
        self.step_height = params["step_height"][2]
        self.speed = params["speed"][2]            # cycles per second
        self.femur_height = params["femur_height"][2]
        self.phase = 0.0
        self.distance = 0.0                         # how far the body has walked, for the ground dots

    def advance(self, dt):
        self.phase = (self.phase + self.speed * dt) % 1.0
        self.distance += gait.body_speed(self.gait, self.step_length, self.speed) * dt

    def states(self):
        return gait.leg_states(self.phase, self.gait, self.step_length, self.step_height, self.femur_height)


def build_figure(model, params, interactive=True):
    import numpy as np
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    from matplotlib.widgets import RadioButtons, Slider

    body = hexlib.GEOMETRY["body"]
    bx, by = body["top_plate"]["extent_x"], body["top_plate"]["extent_y"]
    body_len = body["length_x"]

    fig = plt.figure(figsize=(13, 7.5))
    ax = fig.add_axes([0.04, 0.30, 0.55, 0.66])
    ax.set_aspect("equal")
    ax.set_xlim(-0.17, 0.17)
    ax.set_ylim(-0.17, 0.17)
    ax.set_xlabel("forward  ->  x (m)")
    ax.set_ylabel("left  y (m)")
    ax.set_title("Top view: body fixed in the middle, walking to the right")
    ax.add_patch(Rectangle((bx[0], by[0]), bx[1] - bx[0], by[1] - by[0], fill=False, lw=2, color="0.3"))
    ax.annotate("", xy=(0.15, 0.0), xytext=(0.10, 0.0), arrowprops=dict(arrowstyle="->", color="0.5"))

    gx, gy = np.meshgrid(np.arange(-0.2, 0.2001, 0.05), np.arange(-0.2, 0.2001, 0.05))
    ground = ax.scatter(gx.ravel(), gy.ravel(), s=6, color="0.8", zorder=0)

    legs = {}
    for name in hexlib.LEG_ORDER:
        hx, hy = hexlib.GEOMETRY["legs"][name]["hip_xy"]
        (line,) = ax.plot([hx, hx], [hy, hy], lw=3, solid_capstyle="round", zorder=2)
        foot = ax.scatter([hx], [hy], s=90, zorder=3)
        ax.plot(hx, hy, "ko", ms=5, zorder=4)
        ax.text(hx * 1.0, hy * 1.0 + (0.013 if hy > 0 else -0.019), name, ha="center", fontsize=9, zorder=5)
        legs[name] = (line, foot, (hx, hy))
    info = ax.text(0.02, 0.97, "", transform=ax.transAxes, va="top", family="monospace", fontsize=10,
                   bbox=dict(boxstyle="round", fc="white", ec="0.7"))

    # gait diagram: which leg is on the ground (blue) or in the air (orange) over one cycle
    ad = fig.add_axes([0.66, 0.42, 0.32, 0.46])
    ad.set_xlim(0, 1)
    ad.set_ylim(-0.5, 5.5)
    ad.set_yticks(range(6))
    ad.set_yticklabels(hexlib.LEG_ORDER[::-1])
    ad.set_xlabel("gait phase")
    ad.set_title("Gait diagram (blue = ground, orange = air)")
    cursor = ad.axvline(0, color="k", lw=2)
    bars = []

    def redraw_diagram():
        for b in bars:
            b.remove()
        bars.clear()
        offsets, duty = gait.gait_timing(model.gait)
        for row, name in enumerate(hexlib.LEG_ORDER[::-1]):
            # leg phase = global + offset; swing when leg phase in [duty, 1)
            start = (duty - offsets[name]) % 1.0   # global phase where the swing starts
            length = 1.0 - duty
            segs = [(start, length)] if start + length <= 1.0 else [(start, 1.0 - start), (0.0, start + length - 1.0)]
            bars.append(ad.barh(row, 1.0, left=0, color=BLUE, height=0.6, alpha=0.5))
            for s0, ln in segs:
                bars.append(ad.barh(row, ln, left=s0, color=ORANGE, height=0.6))
        fig.canvas.draw_idle()

    redraw_diagram()

    def update(_=None):
        states = model.states()
        bad = 0
        for s in states:
            line, foot, (hx, hy) = legs[s.name]
            fx, fy = s.foot_body
            ok = s.status == 0
            color = COLORS["bad"] if not ok else (COLORS["ok_swing"] if s.swing else COLORS["ok_stance"])
            bad += 0 if ok else 1
            line.set_data([hx, fx], [hy, fy])
            line.set_color(color)
            foot.set_offsets([[fx, fy]])
            foot.set_color(color)
        ground.set_offsets(np.column_stack([gx.ravel() - (model.distance % 0.05), gy.ravel()]))
        cursor.set_xdata([model.phase, model.phase])
        v = gait.body_speed(model.gait, model.step_length, model.speed)
        info.set_text("gait: %s\nbody speed: %.0f mm/s (%.2f body lengths/s)\nlegs outside limits: %d%s" % (
            model.gait, v * 1000, v / body_len, bad, "   <-- reduce step height/length" if bad else ""))
        info.get_bbox_patch().set_edgecolor(RED if bad else "0.7")

    widgets = {}
    if interactive:
        def slider(rect, label, key, lo, hi, unit_scale, fmt):
            sl = Slider(fig.add_axes(rect), label, lo * unit_scale, hi * unit_scale,
                        valinit=getattr(model, key) * unit_scale, valfmt=fmt)

            def on(v, key=key):
                setattr(model, key, v / unit_scale)
                update()
            sl.on_changed(on)
            return sl

        rr = fig.add_axes([0.66, 0.10, 0.12, 0.17])
        rr.set_title("1. gait type", fontsize=10)
        radio = RadioButtons(rr, gait.GAIT_NAMES, active=gait.GAIT_NAMES.index(model.gait))

        def on_gait(label):
            model.gait = label
            model.phase = 0.0
            redraw_diagram()
            update()
        radio.on_clicked(on_gait)
        widgets["gait"] = radio
        widgets["h"] = slider([0.15, 0.20, 0.38, 0.03], "2. step height (mm)", "step_height", *params["step_height"][:2], 1000, "%.0f")
        widgets["l"] = slider([0.15, 0.15, 0.38, 0.03], "3. step length (mm)", "step_length", *params["step_length"][:2], 1000, "%.0f")
        widgets["s"] = slider([0.15, 0.10, 0.38, 0.03], "4. speed (cycles/s)", "speed", *params["speed"][:2], 1, "%.2f")
        widgets["b"] = slider([0.15, 0.05, 0.38, 0.03], "5. body height (mm)", "femur_height", *params["femur_height"][:2], 1000, "%.0f")
    update()
    return fig, update, widgets


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--snapshot", nargs=2, metavar=("T", "PNG"), help="save one frame at time T seconds and exit")
    ap.add_argument("--gif", metavar="GIF", help="save 4 seconds as a GIF and exit")
    ap.add_argument("--gait", choices=gait.GAIT_NAMES, default="tripod")
    ap.add_argument("--step-height", type=float, help="metres")
    ap.add_argument("--step-length", type=float, help="metres")
    ap.add_argument("--speed", type=float, help="cycles per second")
    ap.add_argument("--body-height", type=float, help="femur axis height in metres")
    a = ap.parse_args()
    headless = bool(a.snapshot or a.gif)
    if headless:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    params = load_params()
    model = Model(params)
    model.gait = a.gait
    for attr, val in (("step_height", a.step_height), ("step_length", a.step_length),
                      ("speed", a.speed), ("femur_height", a.body_height)):
        if val is not None:
            setattr(model, attr, val)
    fig, update, _widgets = build_figure(model, params)

    if a.snapshot:
        t, out = float(a.snapshot[0]), a.snapshot[1]
        model.advance(t)
        update()
        fig.savefig(out, dpi=110)
        print("saved " + out)
        return

    dt = 1 / 25

    def step(_frame):
        model.advance(dt)
        update()
        return []

    if a.gif:
        anim = FuncAnimation(fig, step, frames=int(4 / dt), interval=dt * 1000, blit=False)
        anim.save(a.gif, writer="pillow", fps=25)
        print("saved " + a.gif)
        return

    import time
    last = [time.perf_counter()]

    def tick(_frame):
        now = time.perf_counter()
        model.advance(now - last[0])
        last[0] = now
        update()
        return []

    _anim = FuncAnimation(fig, tick, interval=40, blit=False, cache_frame_data=False)
    plt.show()


if __name__ == "__main__":
    main()
