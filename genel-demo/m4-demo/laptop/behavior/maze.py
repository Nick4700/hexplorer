"""A loop-free maze on a 2D grid, with simulated distance sensors. No drawing here.

Cells are (x, y), x to the right, y up. Directions: 0 = N (+y), 1 = E (+x), 2 = S, 3 = W.
The maze is a spanning tree of the grid (carved by depth-first search with a seed), so it has no
loops: this is the kind of maze the project promises (loop-free), and left-wall following always works.
"""
# M4's gait library (hexlib, gait, mujoco_*) lives in ../../gait/python; behavior code uses it as a neighbour.
import sys as _sys
from pathlib import Path as _Path
_sys.path.insert(0, str(_Path(__file__).resolve().parents[2] / "gait" / "python"))
_sys.path.insert(0, str(_Path(__file__).resolve().parent))
import random
from collections import deque

import hexlib

DIRS = [(0, 1), (1, 0), (0, -1), (-1, 0)]
DIR_NAMES = "NESW"
# Corridor width of one cell. The robot's feet reach about 0.256 m across (yaml footprint), so 0.35 m is
# a demo assumption that leaves some room.
DEFAULT_CELL_M = 0.35


def tof_max_range():
    """Longest distance a ToF sensor reports, read from geometry.yaml (placeholder sensor data)."""
    return hexlib.GEOMETRY["sensors"]["tof"]["range_m"][1]


class Maze:
    def __init__(self, width=8, height=6, seed=1, cell_m=DEFAULT_CELL_M):
        if width < 2 or height < 1:
            raise ValueError("maze too small")
        self.w, self.h, self.seed, self.cell = width, height, seed, cell_m
        self.open = {(x, y): set() for x in range(width) for y in range(height)}
        self._carve(random.Random(seed))
        self.start = (0, 0)
        self.goal = self._farthest(self.start)
        self.start_heading = next(d for d in (1, 0) if self.is_open(0, 0, d))

    def in_grid(self, x, y):
        return 0 <= x < self.w and 0 <= y < self.h

    def is_open(self, x, y, d):
        return d in self.open[(x, y)]

    def neighbour(self, x, y, d):
        return x + DIRS[d][0], y + DIRS[d][1]

    def _carve(self, rng):
        seen = {(0, 0)}
        stack = [(0, 0)]
        while stack:
            x, y = stack[-1]
            options = [d for d in range(4)
                       if self.in_grid(*self.neighbour(x, y, d)) and self.neighbour(x, y, d) not in seen]
            if not options:
                stack.pop()
                continue
            d = rng.choice(options)
            n = self.neighbour(x, y, d)
            self.open[(x, y)].add(d)
            self.open[n].add((d + 2) % 4)
            seen.add(n)
            stack.append(n)

    def _farthest(self, origin):
        dist = {origin: 0}
        q = deque([origin])
        last = origin
        while q:
            c = q.popleft()
            last = c
            for d in self.open[c]:
                n = self.neighbour(*c, d)
                if n not in dist:
                    dist[n] = dist[c] + 1
                    q.append(n)
        return last

    def wall_segments(self):
        """Every closed cell side (also the outer border) as a segment (x1, y1, x2, y2) in metres.
        Maze frame: the middle of cell (x, y) is at (x * cell, y * cell); a cell side lies cell/2 away from it."""
        h = self.cell / 2
        out = []
        for (x, y), opened in sorted(self.open.items()):
            cx, cy = x * self.cell, y * self.cell
            # each side is written once: N and E of every cell, plus S and W only on the border (they are the N/E of a neighbour otherwise)
            if 0 not in opened:
                out.append((cx - h, cy + h, cx + h, cy + h))
            if 1 not in opened:
                out.append((cx + h, cy - h, cx + h, cy + h))
            if y == 0 and 2 not in opened:
                out.append((cx - h, cy - h, cx + h, cy - h))
            if x == 0 and 3 not in opened:
                out.append((cx - h, cy - h, cx - h, cy + h))
        return out

    def passages(self):
        """Number of open connections between cells."""
        return sum(len(s) for s in self.open.values()) // 2

    def distance_ahead(self, x, y, d, max_range=None):
        """What a distance sensor looking in direction d from the middle of cell (x, y) would read, in metres."""
        max_range = tof_max_range() if max_range is None else max_range
        n = 0
        while self.is_open(x, y, d):
            x, y = self.neighbour(x, y, d)
            n += 1
        return min(self.cell * (0.5 + n), max_range)

    def sense(self, x, y, heading):
        """(front, left, right) distances in metres for a robot at cell (x, y) facing `heading`."""
        return (self.distance_ahead(x, y, heading),
                self.distance_ahead(x, y, (heading - 1) % 4),
                self.distance_ahead(x, y, (heading + 1) % 4))
