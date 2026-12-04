"""Maze behavior + leg gait together: the wall-following plan is walked by the simulated hexapod in MuJoCo.

wall_follow.run() says what to do (turn left/right, go one cell). Here every command becomes a gait command:
  - one cell: tripod steps of 35 mm for 5 gait cycles = exactly 0.35 m
  - a turn: turning in place (up to 15 degrees per step) until the heading is right
A heading controller keeps the robot straight and finishes each turn (the IMU yaw is compared to the wanted heading).
The maze walls are in the physics model (10 mm thick, 100 mm high boxes on every closed cell side), so a robot that
drifts into a wall really touches it: the run counts physics steps with wall contact (it must be 0). Also checked:
dead reckoning, i.e. how far the robot ends up from the cell centre it should be in. The corridor tolerance is
(cell width - foot span) / 2.

  ./mj.sh python/maze_walk.py --width 4 --height 3 --seed 2
"""
# M4's gait library (hexlib, gait, mujoco_*) lives in ../../gait/python; behavior code uses it as a neighbour.
import sys as _sys
from pathlib import Path as _Path
_sys.path.insert(0, str(_Path(__file__).resolve().parents[2] / "gait" / "python"))
_sys.path.insert(0, str(_Path(__file__).resolve().parent))
import argparse
import math

import hexlib
import maze as mz
import mujoco_walk
import wall_follow as wf

FREQ = 0.5
DUTY = 0.5          # tripod
CYCLES_PER_CELL = 5
CYCLES_PER_TURN = 3  # 90 degrees: 30 deg per cycle (15 deg per step / duty 0.5)
YAW_STEP = math.radians(15)


def commands(res, maze):
    """List of (kind, key index) from the wall-following keys: ('turn', deg CCW) or ('cell', None)."""
    out = []
    for a, b in zip(res.keys, res.keys[1:]):
        if (a.x, a.y) != (b.x, b.y):
            out.append(("cell", b))
        else:
            out.append(("turn", b))
    return out


KP = 1.0             # heading controller: turn rate (rad/s) per rad of heading error
TOL_DEG = 2.0        # a turn is finished when the heading is within this


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


def world_walls(maze):
    """The maze walls as segments in the robot's start frame: the robot starts at the origin of the world, facing +x,
    in the middle of the start cell. (The maze frame is shifted to the start cell and turned by -start heading.)"""
    ang0 = wf.angle_of(maze.start_heading)
    sx, sy = maze.start
    a = math.radians(-ang0)
    ca, sa = math.cos(a), math.sin(a)

    def tf(x, y):
        x, y = x - sx * maze.cell, y - sy * maze.cell
        return x * ca - y * sa, x * sa + y * ca
    return [tf(x1, y1) + tf(x2, y2) for x1, y1, x2, y2 in maze.wall_segments()]


def run(maze, verbose=True, walls=True):
    res = wf.run(maze)
    ang0 = wf.angle_of(maze.start_heading)
    sx, sy = maze.start
    cell_len = maze.cell
    step = cell_len * DUTY / CYCLES_PER_CELL          # body moves step/duty per cycle
    w = mujoco_walk.Walker("tripod", step_length=step, step_height=0.015, speed=FREQ,
                         walls=world_walls(maze) if walls else None)
    w.target = (0.0, 0.0)
    psi = 0.0                                          # wanted heading (deg CCW), the IMU yaw is compared to it
    prev_angle = res.keys[0].angle
    worst, rows = 0.0, []

    def drive(L, seconds=None, until_aligned=False, min_s=0.0, max_s=20.0):
        """Walk with step length L and keep the heading at psi (yaw feedback). Stops after `seconds`,
        or (until_aligned) once the heading is within TOL_DEG, after at least min_s."""
        t0 = w.t
        while True:
            err = wrap(psi - w.pose()[3])
            yaw_cmd = max(-YAW_STEP, min(YAW_STEP, KP * math.radians(err)))
            w.target = (L, yaw_cmd)
            w.tick()
            el = w.t - t0
            if seconds is not None and el >= seconds:
                return el
            if until_aligned and ((el >= min_s and abs(err) < TOL_DEG) or el >= max_s):
                return el

    while w.t < mujoco_walk.HOLD_S + 1.0 / FREQ:       # stand, then start walking
        w.tick()
    t_start = w.t
    for kind, key in commands(res, maze):
        if kind == "turn":
            psi += key.angle - prev_angle              # degrees CCW
            prev_angle = key.angle
            drive(0.0, until_aligned=True, min_s=1.0 / FREQ)
        else:
            drive(step, seconds=CYCLES_PER_CELL / FREQ)
            drive(0.0, seconds=1.0 / FREQ)              # one settling cycle, no steps
            ex, ey = (key.x - sx) * cell_len, (key.y - sy) * cell_len
            a = math.radians(-ang0)
            ex, ey = ex * math.cos(a) - ey * math.sin(a), ex * math.sin(a) + ey * math.cos(a)
            x, y, z, yaw, tilt = w.pose()
            err = math.hypot(x - ex, y - ey)
            worst = max(worst, err)
            rows.append((key.x, key.y, err * 1000, wrap(yaw - psi), tilt))
            if verbose:
                print("  cell (%d,%d): position error %5.1f mm, heading error %+5.1f deg, tilt %.1f" % rows[-1])
    return {"found": res.found, "moves": res.moves, "turns": res.turns, "time": w.t - t_start,
            "worst_err": worst, "rows": rows, "wall_contacts": w.wall_contacts, "touched": sorted(w.touched),
            "walls": len(w.wall_ids), "fell": any(r[4] > 45 for r in rows),
            "tolerance": (maze.cell - 0.256) / 2}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--width", type=int, default=4)
    ap.add_argument("--height", type=int, default=3)
    ap.add_argument("--seed", type=int, default=2)
    ap.add_argument("--no-walls", action="store_true", help="leave the walls out of the physics (dead reckoning check only)")
    a = ap.parse_args()
    m = mz.Maze(a.width, a.height, a.seed)
    print("maze %dx%d seed %d, cell %.2f m" % (a.width, a.height, a.seed, m.cell))
    r = run(m, walls=not a.no_walls)
    print("goal found by the plan: %s; %d moves, %d turns; walking time %.0f s (%.1f min)" % (
        r["found"], r["moves"], r["turns"], r["time"], r["time"] / 60))
    print("worst position error %.0f mm, corridor tolerance %.0f mm -> %s" % (
        r["worst_err"] * 1000, r["tolerance"] * 1000, "stays in the corridor" if r["worst_err"] < r["tolerance"] else "would hit a wall"))
    if r["walls"]:
        print("wall contacts in the physics (%d wall boxes): %d steps%s -> %s" % (
            r["walls"], r["wall_contacts"], " (" + ", ".join(r["touched"]) + ")" if r["touched"] else "",
            "never touched a wall" if r["wall_contacts"] == 0 else "TOUCHED A WALL"))


if __name__ == "__main__":
    main()
