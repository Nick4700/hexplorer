"""Left-wall-following behavior. It only sees three distances, like the real robot would (ToF sensors).

decide(front, left, right, cell_m) -> "left" | "forward" | "right" | "back"
run(maze) drives a simulated robot through the maze with it.
"""
# M4's gait library (hexlib, gait, mujoco_*) lives in ../../gait/python; behavior code uses it as a neighbour.
import sys as _sys
from pathlib import Path as _Path
_sys.path.insert(0, str(_Path(__file__).resolve().parents[2] / "gait" / "python"))
_sys.path.insert(0, str(_Path(__file__).resolve().parent))
from dataclasses import dataclass, field

import maze as mz

LEFT, FORWARD, RIGHT, BACK = "left", "forward", "right", "back"


def decide(front, left, right, cell_m):
    """Keep the left hand on the wall: left if open, else straight, else right, else turn around.

    A wall right next to the robot reads about half a cell; an open cell adds a full cell or more, so the
    midpoint between the two (one cell) tells wall from opening.
    """
    if left >= cell_m:
        return LEFT
    if front >= cell_m:
        return FORWARD
    if right >= cell_m:
        return RIGHT
    return BACK


@dataclass
class Key:
    """One moment of the run, used to draw it: cell, heading (0..3), unwrapped angle in degrees, move number."""
    x: int
    y: int
    heading: int
    angle: float
    move: int


@dataclass
class Result:
    keys: list = field(default_factory=list)
    moves: int = 0          # one move = optional turn(s) plus one step to the next cell
    turns: int = 0          # 90 degree turns
    found: bool = False     # reached the goal marker
    path: list = field(default_factory=list)   # cells visited in order


def angle_of(heading):
    return 90.0 - 90.0 * heading  # degrees counter-clockwise from +x


def run(maze, max_moves=None):
    """Follow the left wall from the start until the goal cell, or give up after max_moves."""
    max_moves = 4 * maze.w * maze.h if max_moves is None else max_moves
    x, y = maze.start
    h = maze.start_heading
    ang = angle_of(h)
    res = Result()
    res.keys.append(Key(x, y, h, ang, 0))
    res.path.append((x, y))
    while (x, y) != maze.goal and res.moves < max_moves:
        front, left, right = maze.sense(x, y, h)
        move = decide(front, left, right, maze.cell)
        turns = {FORWARD: [], LEFT: [-1], RIGHT: [1], BACK: [1, 1]}[move]
        res.moves += 1
        for t in turns:                     # t = -1 turns left (counter-clockwise), +1 turns right
            h = (h + t) % 4
            ang -= 90.0 * t
            res.turns += 1
            res.keys.append(Key(x, y, h, ang, res.moves))
        if not maze.is_open(x, y, h):       # cannot happen if decide() is right; guard against walking through walls
            raise RuntimeError("tried to walk through a wall at %s heading %d" % ((x, y), h))
        x, y = maze.neighbour(x, y, h)
        res.keys.append(Key(x, y, h, ang, res.moves))
        res.path.append((x, y))
    res.found = (x, y) == maze.goal
    return res
