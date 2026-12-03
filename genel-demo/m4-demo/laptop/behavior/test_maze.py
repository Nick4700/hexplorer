"""Tests for the maze and the wall-following behavior. Run: python3 -m unittest discover -s python -v"""
# M4's gait library (hexlib, gait, mujoco_*) lives in ../../gait/python; behavior code uses it as a neighbour.
import sys as _sys
from pathlib import Path as _Path
_sys.path.insert(0, str(_Path(__file__).resolve().parents[2] / "gait" / "python"))
_sys.path.insert(0, str(_Path(__file__).resolve().parent))
import unittest
from collections import deque

import maze as mz
import wall_follow as wf

CELL = mz.DEFAULT_CELL_M


class TestMaze(unittest.TestCase):
    def test_loop_free_and_connected(self):
        for seed in range(30):
            m = mz.Maze(8, 6, seed)
            self.assertEqual(m.passages(), 8 * 6 - 1, "a tree has cells-1 passages (seed %d)" % seed)
            seen, q = {m.start}, deque([m.start])
            while q:
                c = q.popleft()
                for d in m.open[c]:
                    n = m.neighbour(*c, d)
                    if n not in seen:
                        seen.add(n)
                        q.append(n)
            self.assertEqual(len(seen), 48, "every cell reachable (seed %d)" % seed)

    def test_walls_are_symmetric_and_border_is_closed(self):
        m = mz.Maze(7, 5, 3)
        for (x, y), ds in m.open.items():
            for d in ds:
                n = m.neighbour(x, y, d)
                self.assertTrue(m.in_grid(*n))
                self.assertIn((d + 2) % 4, m.open[n])

    def test_same_seed_same_maze(self):
        self.assertEqual(mz.Maze(8, 6, 5).open, mz.Maze(8, 6, 5).open)
        self.assertNotEqual(mz.Maze(8, 6, 5).open, mz.Maze(8, 6, 6).open)

    def test_goal_is_far_from_start(self):
        m = mz.Maze(8, 6, 1)
        self.assertNotEqual(m.goal, m.start)

    def test_sensor_readings(self):
        m = mz.Maze(3, 1, 0)  # one row, so it is a corridor: (0,0)-(1,0)-(2,0)
        self.assertEqual(m.start_heading, 1)
        front, left, right = m.sense(0, 0, 1)
        self.assertAlmostEqual(front, CELL * 2.5)    # two open cells, then the wall
        self.assertAlmostEqual(left, CELL * 0.5)     # wall right next to the robot
        self.assertAlmostEqual(right, CELL * 0.5)
        self.assertAlmostEqual(m.distance_ahead(0, 0, 1, max_range=0.5), 0.5)  # sensor range limit


class TestDecide(unittest.TestCase):
    wall, free = CELL * 0.5, CELL * 1.5

    def test_prefers_left(self):
        self.assertEqual(wf.decide(self.free, self.free, self.free, CELL), wf.LEFT)
        self.assertEqual(wf.decide(self.wall, self.free, self.wall, CELL), wf.LEFT)

    def test_straight_when_left_is_wall(self):
        self.assertEqual(wf.decide(self.free, self.wall, self.free, CELL), wf.FORWARD)

    def test_right_when_only_right_open(self):
        self.assertEqual(wf.decide(self.wall, self.wall, self.free, CELL), wf.RIGHT)

    def test_turn_around_in_dead_end(self):
        self.assertEqual(wf.decide(self.wall, self.wall, self.wall, CELL), wf.BACK)


class TestRun(unittest.TestCase):
    def test_finds_goal_in_many_mazes(self):
        for size in ((8, 6), (5, 5), (12, 9), (2, 2), (20, 1)):
            for seed in range(25):
                m = mz.Maze(*size, seed)
                r = wf.run(m)
                self.assertTrue(r.found, "size %s seed %d" % (size, seed))
                # In a tree, wall following walks every corridor at most twice: at most 2*(cells-1) moves.
                self.assertLessEqual(r.moves, 2 * (m.w * m.h - 1), "size %s seed %d" % (size, seed))

    def test_never_walks_through_a_wall(self):
        m = mz.Maze(10, 8, 4)
        r = wf.run(m)
        for a, b in zip(r.path, r.path[1:]):
            d = [m.neighbour(*a, d) for d in range(4)].index(b)
            self.assertTrue(m.is_open(*a, d))

    def test_keys_are_consistent(self):
        m = mz.Maze(8, 6, 2)
        r = wf.run(m)
        self.assertEqual(r.keys[0].move, 0)
        self.assertEqual((r.keys[-1].x, r.keys[-1].y), m.goal)
        for a, b in zip(r.keys, r.keys[1:]):
            same_cell = (a.x, a.y) == (b.x, b.y)
            if same_cell:   # a turn: exactly 90 degrees
                self.assertAlmostEqual(abs(b.angle - a.angle), 90.0)
            else:           # a step: one cell, no rotation
                self.assertEqual(abs(a.x - b.x) + abs(a.y - b.y), 1)
                self.assertEqual(a.angle, b.angle)
        for k in r.keys:
            self.assertEqual(k.heading, round((90 - k.angle) / 90) % 4)

    def test_gives_up_instead_of_looping_forever(self):
        m = mz.Maze(8, 6, 1)
        r = wf.run(m, max_moves=3)
        self.assertFalse(r.found)
        self.assertEqual(r.moves, 3)


if __name__ == "__main__":
    unittest.main()
