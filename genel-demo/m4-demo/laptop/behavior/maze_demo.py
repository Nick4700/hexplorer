#!/usr/bin/env python3
"""Demo 4: left-wall-following robot in a loop-free maze (2D grid).

Run:
  python3 python/maze_demo.py                         # window with buttons
  python3 python/maze_demo.py --seed 7 --width 10 --height 7
  python3 python/maze_demo.py --snapshot end out.png  # a picture (a number = which step), no window
  python3 python/maze_demo.py --gif out.gif           # whole run as a GIF, no window

Green S = start, gold G = destination marker (the ArUco marker in the real project). The robot only knows
three distances (front, left, right). The coloured rays show them: red = wall close, green = open.
"""
# M4's gait library (hexlib, gait, mujoco_*) lives in ../../gait/python; behavior code uses it as a neighbour.
import sys as _sys
from pathlib import Path as _Path
_sys.path.insert(0, str(_Path(__file__).resolve().parents[2] / "gait" / "python"))
_sys.path.insert(0, str(_Path(__file__).resolve().parent))
import argparse
import math
import sys
import time
from pathlib import Path

import matplotlib

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gait  # noqa: E402
import hexlib  # noqa: E402
import maze as mz  # noqa: E402
import wall_follow as wf  # noqa: E402

TRAIL, WALL, GOAL = "tab:blue", "0.15", "gold"


class App:
    def __init__(self, width, height, seed):
        self.w, self.h, self.seed = width, height, seed
        self.playing = True
        self.rate = 4.0          # animation steps per second
        self.progress = 0.0      # position along the list of keys (float)
        self.last = time.perf_counter()
        self.load()

    def load(self):
        self.maze = mz.Maze(self.w, self.h, self.seed)
        self.result = wf.run(self.maze)
        self.progress = 0.0

    # ---- drawing -----------------------------------------------------------------------------------
    def build(self):
        import matplotlib.pyplot as plt
        from matplotlib.widgets import Button, Slider
        self.plt = plt
        self.fig = plt.figure(figsize=(11, 8))
        self.ax = self.fig.add_axes([0.04, 0.16, 0.92, 0.78])
        self.ax.set_aspect("equal")
        self.ax.axis("off")
        self.static = []
        self.draw_maze()
        (self.trail,) = self.ax.plot([], [], color=TRAIL, lw=2.5, alpha=0.7, zorder=3)
        self.robot = self.ax.fill([], [], color="tab:red", zorder=6)[0]
        self.rays = [self.ax.plot([], [], lw=2, zorder=5)[0] for _ in range(3)]
        self.info = self.ax.text(0.01, 1.0, "", transform=self.ax.transAxes, va="bottom", family="monospace", fontsize=10)

        self.btn_play = Button(self.fig.add_axes([0.04, 0.04, 0.12, 0.06]), "pause")
        self.btn_play.on_clicked(self.toggle)
        self.btn_restart = Button(self.fig.add_axes([0.18, 0.04, 0.12, 0.06]), "restart")
        self.btn_restart.on_clicked(self.restart)
        self.btn_new = Button(self.fig.add_axes([0.32, 0.04, 0.14, 0.06]), "new maze")
        self.btn_new.on_clicked(self.new_maze)
        self.sl = Slider(self.fig.add_axes([0.62, 0.05, 0.30, 0.04]), "speed (steps/s)", 1, 20, valinit=self.rate, valfmt="%.0f")
        self.sl.on_changed(lambda v: setattr(self, "rate", v))
        self.draw(self.progress)

    def draw_maze(self):
        from matplotlib.collections import LineCollection
        from matplotlib.patches import Rectangle
        for artist in self.static:
            artist.remove()
        self.static = []
        m = self.maze
        segs = set()
        for (x, y) in m.open:
            for d in range(4):
                if m.is_open(x, y, d):
                    continue
                a, b = [((x, y + 1), (x + 1, y + 1)), ((x + 1, y), (x + 1, y + 1)),
                        ((x, y), (x + 1, y)), ((x, y), (x, y + 1))][d]
                segs.add((a, b))
        lc = LineCollection(list(segs), colors=WALL, linewidths=3, zorder=2, capstyle="round")
        self.ax.add_collection(lc)
        self.static.append(lc)
        sx, sy = m.start
        gx, gy = m.goal
        self.static.append(self.ax.add_patch(Rectangle((sx + 0.15, sy + 0.15), 0.7, 0.7, color="tab:green", alpha=0.35, zorder=1)))
        self.static.append(self.ax.add_patch(Rectangle((gx + 0.2, gy + 0.2), 0.6, 0.6, color=GOAL, zorder=1)))
        self.static.append(self.ax.text(sx + 0.5, sy + 0.5, "S", ha="center", va="center", fontsize=14, color="darkgreen", zorder=1))
        self.static.append(self.ax.text(gx + 0.5, gy + 0.5, "G", ha="center", va="center", fontsize=14, color="black", zorder=1))
        self.ax.set_xlim(-0.2, m.w + 0.2)
        self.ax.set_ylim(-0.2, m.h + 0.2)

    def state_at(self, p):
        keys = self.result.keys
        p = max(0.0, min(p, len(keys) - 1))
        i = int(p)
        f = p - i
        a = keys[i]
        b = keys[min(i + 1, len(keys) - 1)]
        x = a.x + (b.x - a.x) * f + 0.5
        y = a.y + (b.y - a.y) * f + 0.5
        ang = a.angle + (b.angle - a.angle) * f
        return i, x, y, ang

    def draw(self, p):
        i, x, y, ang = self.state_at(p)
        keys = self.result.keys
        k = keys[i]
        # trail through the cell centres visited so far, then the robot's current position
        tx = [q.x + 0.5 for q in keys[:i + 1]] + [x]
        ty = [q.y + 0.5 for q in keys[:i + 1]] + [y]
        self.trail.set_data(tx, ty)
        # robot: a triangle pointing along its heading
        r = math.radians(ang)
        pts = [(0.30, 0.0), (-0.22, 0.2), (-0.22, -0.2)]
        self.robot.set_xy([(x + px * math.cos(r) - py * math.sin(r), y + px * math.sin(r) + py * math.cos(r)) for px, py in pts])
        # what the sensors read at the last whole step
        front, left, right = self.maze.sense(k.x, k.y, k.heading)
        for line, rel, dist in zip(self.rays, (0, -1, 1), (front, left, right)):
            d = (k.heading + rel) % 4
            dx, dy = mz.DIRS[d]
            length = dist / self.maze.cell
            line.set_data([k.x + 0.5, k.x + 0.5 + dx * length], [k.y + 0.5, k.y + 0.5 + dy * length])
            line.set_color("tab:red" if dist < self.maze.cell else "tab:green")
        res = self.result
        done = i >= len(keys) - 1
        walked_cells = sum(1 for a, b in zip(res.path, res.path[1:]))
        v = gait.body_speed("tripod", hexlib_default_length(), 0.5)
        walk_s = walked_cells * self.maze.cell / v
        status = ("DESTINATION FOUND" if res.found else "gave up") if done else "searching..."
        self.info.set_text("maze %dx%d seed %d | step %d/%d | %s\nwhole run: %d moves, %d turns; walking %.1f m, about %.0f min at the tripod default speed (%.0f mm/s)" % (
            self.maze.w, self.maze.h, self.maze.seed, k.move, res.moves, status,
            res.moves, res.turns, walked_cells * self.maze.cell, walk_s / 60, v * 1000))

    # ---- controls ----------------------------------------------------------------------------------
    def toggle(self, _=None):
        self.playing = not self.playing
        self.btn_play.label.set_text("pause" if self.playing else "play")

    def restart(self, _=None):
        self.progress = 0.0
        self.playing = True
        self.btn_play.label.set_text("pause")

    def new_maze(self, _=None):
        self.seed += 1
        self.load()
        self.draw_maze()
        self.restart()

    def tick(self, _frame=None):
        now = time.perf_counter()
        dt = now - self.last
        self.last = now
        if self.playing:
            self.progress = min(self.progress + self.rate * dt, len(self.result.keys) - 1)
        self.draw(self.progress)
        return []


def hexlib_default_length():
    import yaml
    with open(hexlib.ROOT.parent / "config" / "gait_params.yaml", encoding="utf-8") as f:
        return yaml.safe_load(f)["step_length"]["default"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--width", type=int, default=8)
    ap.add_argument("--height", type=int, default=6)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--snapshot", nargs=2, metavar=("STEP", "PNG"), help="STEP = 'end' or a number of animation steps")
    ap.add_argument("--gif", metavar="GIF")
    a = ap.parse_args()
    if a.snapshot or a.gif:
        matplotlib.use("Agg")
    from matplotlib.animation import FuncAnimation

    app = App(a.width, a.height, a.seed)
    app.build()
    n = len(app.result.keys) - 1

    if a.snapshot:
        step = n if a.snapshot[0] == "end" else float(a.snapshot[0])
        app.progress = step
        app.draw(step)
        app.fig.savefig(a.snapshot[1], dpi=100)
        print("saved %s (run: %d moves, found=%s)" % (a.snapshot[1], app.result.moves, app.result.found))
        return
    if a.gif:
        sub = 3  # frames per step
        seq = [i / sub for i in range(0, n * sub + 1)] + [n] * 10

        def f(p):
            app.draw(p)
            return []
        anim = FuncAnimation(app.fig, f, frames=seq, blit=False)
        anim.save(a.gif, writer="pillow", fps=15)
        print("saved " + a.gif)
        return

    _anim = FuncAnimation(app.fig, app.tick, interval=40, blit=False, cache_frame_data=False)
    app.plt.show()


if __name__ == "__main__":
    main()
