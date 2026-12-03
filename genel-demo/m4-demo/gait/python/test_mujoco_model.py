"""Checks that the MuJoCo model generated from geometry.yaml agrees with the C kinematics.

Needs the mujoco package. Without it the tests are skipped. Run for example:
  PYTHONPATH=~/venvs/mujoco/lib/python3.14/site-packages python3 -m unittest discover -s python -v
"""
import math
import random
import sys
import unittest
from pathlib import Path

import hexlib

sys.path.insert(0, str(hexlib.ROOT / "tools"))
import gen_mujoco  # noqa: E402

try:
    import mujoco
    import numpy as np
    import mujoco_stand
    import mujoco_walk
except ImportError:  # pragma: no cover
    mujoco = None


@unittest.skipIf(mujoco is None, "mujoco is not installed")
class TestModel(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.g = hexlib.GEOMETRY
        cls.model = mujoco.MjModel.from_xml_string(gen_mujoco.build_xml(cls.g))
        cls.data = mujoco.MjData(cls.model)

    def jid(self, leg, part):
        return mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "%s_%s" % (leg, part))

    def tip_in_leg_frame(self, leg, q):
        """Foot tip from MuJoCo, torso fixed at the origin, written in the leg frame."""
        m, d = self.model, self.data
        mujoco.mj_resetData(m, d)
        for part, angle in zip(("coxa", "femur", "tibia"), q):
            d.qpos[m.jnt_qposadr[self.jid(leg, part)]] = angle
        mujoco.mj_kinematics(m, d)
        site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, leg + "_tip")
        p = d.site_xpos[site] - d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "torso")]
        info = self.g["legs"][leg]
        hx, hy = info["hip_xy"]
        c, s = math.cos(info["yaw"]), math.sin(info["yaw"])
        dx, dy = p[0] - hx, p[1] - hy
        return c * dx + s * dy, -s * dx + c * dy, p[2]   # rotate by -yaw

    def test_foot_matches_c_forward_kinematics(self):
        rng = random.Random(1)
        for leg in hexlib.LEG_ORDER:
            for _ in range(200):
                q = (rng.uniform(-0.61, 0.61), rng.uniform(-0.78, 1.04), rng.uniform(-1.04, 0.87))
                expected = hexlib.fk(hexlib.leg_index(leg), *q)
                got = self.tip_in_leg_frame(leg, q)
                for a, b in zip(expected, got):
                    self.assertAlmostEqual(a, b, places=9, msg="%s %s" % (leg, q))

    def test_zero_pose(self):
        for leg in hexlib.LEG_ORDER:
            x, y, z = self.tip_in_leg_frame(leg, (0, 0, 0))
            self.assertAlmostEqual(x, 0.02 + 0.036, places=9)   # femur axis offset + femur length
            self.assertAlmostEqual(z, self.g['leg_chain']['femur_axis_offset_z']['value'] - 0.0538, places=9)  # straight down

    def test_total_mass_matches_yaml(self):
        self.assertAlmostEqual(self.model.body_subtreemass[1], self.g["mass_total"], places=3)  # yaml total is rounded

    def test_joint_ranges_match_yaml(self):
        jl = self.g["joint_limits"]
        for leg in hexlib.LEG_ORDER:
            for part in ("coxa", "femur", "tibia"):
                lo, hi = self.model.jnt_range[self.jid(leg, part)]
                self.assertAlmostEqual(lo, jl[part]["min"], places=9)
                self.assertAlmostEqual(hi, jl[part]["max"], places=9)

    def test_servo_torque_cap(self):
        stall = self.g["servo"]["stall_torque"]["value"]
        self.assertEqual(self.model.nu, 18)
        for i in range(self.model.nu):
            lo, hi = self.model.actuator_forcerange[i]
            self.assertAlmostEqual(hi, stall)
            self.assertAlmostEqual(lo, -stall)

    def test_robot_collides_only_with_the_floor(self):
        m, d = self.model, self.data
        mujoco.mj_resetData(m, d)
        d.qpos[2] = 0.0  # torso at ground level: lots of overlap with the floor, none between robot parts
        mujoco.mj_forward(m, d)
        floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
        self.assertGreater(d.ncon, 0)
        for c in d.contact[:d.ncon]:
            self.assertIn(floor, (c.geom1, c.geom2))


@unittest.skipIf(mujoco is None, "mujoco is not installed")
class TestStanding(unittest.TestCase):
    """Physics checks: the robot stands, the floor carries its weight, servos stay under the cap."""

    @classmethod
    def setUpClass(cls):
        cls.model = mujoco_stand.load_model()

    def test_stands_on_six_legs(self):
        r = mujoco_stand.stand(seconds=2.0, model=self.model)
        self.assertAlmostEqual(r["femur_axis_height"], r["height"], delta=0.002)  # within 2 mm of the target
        self.assertLess(r["tilt_deg"], 1.0)
        self.assertEqual(r["feet"], 6)
        self.assertEqual(r["saturated"], 0)
        self.assertLess(r["torque"]["femur"][0], 0.5 * r["stall"])

    def test_stands_on_three_legs_like_a_tripod_stance(self):
        for group in ("A", "B"):
            raised = tuple(hexlib.GEOMETRY["tripod_groups"][group])
            r = mujoco_stand.stand(seconds=2.0, model=self.model, raised=raised)
            self.assertEqual(r["feet"], 3, group)
            self.assertLess(r["tilt_deg"], 1.0, group)
            self.assertAlmostEqual(r["femur_axis_height"], r["height"], delta=0.003, msg=group)
            self.assertEqual(r["saturated"], 0, group)

    def test_floor_force_equals_weight(self):
        m = self.model
        d = mujoco.MjData(m)
        env = hexlib.GEOMETRY["operating_envelope"]
        h = env["nominal_femur_axis_height"]["value"]
        mujoco_stand.place(m, d, mujoco_stand.stand_angles(env["nominal_stance_reach"]["value"], h), h)
        for _ in range(int(2.0 / m.opt.timestep)):
            mujoco.mj_step(m, d)
        total = 0.0
        f6 = np.zeros(6)
        for i in range(d.ncon):
            mujoco.mj_contactForce(m, d, i, f6)
            total += f6[0] * d.contact[i].frame[2]   # normal force (contact x axis) times its z component
        weight = m.body_subtreemass[1] * 9.81
        self.assertAlmostEqual(total / weight, 1.0, delta=0.02)

    def test_femur_torque_matches_a_hand_calculation(self):
        # 6 legs share the weight; each foot is `reach` out from the femur axis. Femur torque is about
        # (weight / 6) * reach, a little less because the leg's own weight acts on the other side.
        env = hexlib.GEOMETRY["operating_envelope"]
        reach = 0.040
        r = mujoco_stand.stand(reach=reach, seconds=2.0, model=self.model)
        hand = self.model.body_subtreemass[1] * 9.81 / 6 * reach
        self.assertAlmostEqual(r["torque"]["femur"][1] / hand, 1.0, delta=0.15)


@unittest.skipIf(mujoco is None, "mujoco is not installed")
class TestWalking(unittest.TestCase):
    """The gait from gait.py, played on the physics model, walks as the gait maths predicts."""

    @classmethod
    def setUpClass(cls):
        cls.model = mujoco_stand.load_model()

    def check(self, r, tol=0.10):
        self.assertIsNone(r["fell"])
        self.assertLess(r["tilt_max"], 5.0)
        self.assertAlmostEqual(r["speed"] / r["predicted"], 1.0, delta=tol)
        self.assertLess(abs(r["lateral"]), 0.010)       # less than 10 mm sideways drift in the window
        self.assertLess(abs(r["yaw_change"]), 3.0)
        self.assertEqual(r["bad_poses"], 0)

    def test_tripod_walks_forward_at_the_predicted_speed(self):
        r = mujoco_walk.walk(8.0, model=self.model, gait_name="tripod")
        self.check(r)
        self.assertGreaterEqual(r["speed"] / hexlib.GEOMETRY["body"]["length_x"], 0.15)  # project promise: >= 0.15 L/s
        self.assertLess(r["femur_peak"], 0.8 * r["stall"])

    def test_tripod_walks_backward_at_the_predicted_speed(self):
        r = mujoco_walk.walk(8.0, model=self.model, gait_name="tripod", step_length=-0.04)
        self.check(r)
        self.assertLess(r["speed"], 0)

    def test_tripod_turns_in_place_at_the_predicted_rate(self):
        r = mujoco_walk.walk(10.0, model=self.model, gait_name="tripod", step_length=0.0, yaw_step=math.radians(15))
        self.assertIsNone(r["fell"])
        self.assertEqual(r["bad_poses"], 0)
        self.assertAlmostEqual(r["yaw_rate"] / r["yaw_predicted"], 1.0, delta=0.10)
        self.assertLess(abs(r["lateral"]), 0.010)

    def test_wave_walks_forward_at_the_predicted_speed(self):
        r = mujoco_walk.walk(8.0, model=self.model, gait_name="wave", speed=0.7)
        self.check(r)
        self.assertGreaterEqual(r["speed"] / hexlib.GEOMETRY["body"]["length_x"], 0.15)

    def test_slippery_floor_still_walks_on_flat_ground(self):
        r = mujoco_walk.walk(8.0, gait_name="tripod", friction=0.2)
        self.check(r)


if __name__ == "__main__":
    unittest.main()


@unittest.skipIf(mujoco is None, "mujoco is not installed")
class TestClimbingAndMaze(unittest.TestCase):
    def test_climbs_a_step_of_0_3_H_with_a_raised_body(self):
        # project promise: climb 0.3 H (H = 76.6 mm, so 23 mm). Needs the body raised to 55 mm and 26 mm step height.
        h = 0.023
        w = mujoco_walk.Walker(femur_height=0.055, step_height=0.026, step=(0.14, h))
        z0 = None
        while w.t < 18:
            w.tick()
            if w.t > 1.0 and z0 is None:
                z0 = w.pose()[2]
        x, y, z, yaw, tilt = w.pose()
        self.assertGreater(x, 0.30)                        # well past the step edge (0.14 m)
        self.assertGreater(z - z0, 0.9 * h)                # the body rose with the step
        self.assertLess(tilt, 15.0)
        self.assertEqual(w.bad_poses, 0)

    def test_maze_plan_walked_by_the_robot_stays_in_the_corridor(self):
        import sys
        from pathlib import Path
        sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "laptop" / "behavior"))  # M4's behavior code
        import maze as mz
        import maze_walk
        r = maze_walk.run(mz.Maze(3, 2, seed=1), verbose=False)
        self.assertTrue(r["found"])
        self.assertFalse(r["fell"])
        self.assertLess(r["worst_err"], r["tolerance"])
        for row in r["rows"]:
            self.assertLess(abs(row[3]), 5.0)              # heading error in degrees at every cell
