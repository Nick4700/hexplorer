"""M4 P6: the five gait parameters each have a visible effect, and the parameter manager (S5) changes them safely.

Run:  ./mj.sh -m unittest discover -s python        (from gait/; needs only the C library, no MuJoCo)
"""
import math
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gait  # noqa: E402
import hexlib  # noqa: E402
import params  # noqa: E402
from params import GaitParams, ParameterManager  # noqa: E402

DT = 0.005
MM = 0.001


def settled(**kw):
    """A manager that has arrived at the requested values."""
    m = ParameterManager(GaitParams(**kw) if kw else None)
    params.settle(m)
    return m


class TestRangeCheck(unittest.TestCase):
    def test_values_outside_the_config_ranges_are_clamped_and_reported(self):
        m = ParameterManager()
        notes = m.request(speed=7.0, step_length=0.5)
        self.assertEqual(m.target.speed, m.ranges["speed"][1])
        self.assertLessEqual(m.target.step_length, m.ranges["step_length"][1])
        self.assertTrue(any("speed" in n for n in notes) and any("step_length" in n for n in notes))

    def test_not_a_number_is_ignored_and_reported(self):
        m = ParameterManager()
        before = m.target
        notes = m.request(speed=float("nan"), step_height="high")
        self.assertEqual(m.target, before)
        self.assertEqual(len([n for n in notes if "not a number" in n]), 2)

    def test_unknown_parameter_is_an_error(self):
        with self.assertRaises(ValueError):
            ParameterManager().request(colour="red")

    def test_ripple_is_a_target_and_is_refused(self):
        m = ParameterManager()
        notes = m.request(gait="ripple")
        self.assertEqual(m.target.gait, "tripod")
        self.assertIn("target", notes[0])
        self.assertIn("unknown", ParameterManager().request(gait="hop")[0])

    def test_body_height_beyond_the_legs_is_limited_to_the_yaml_range(self):
        m = ParameterManager()
        m.request(body_height=-0.05)                       # the config allows -50 mm, the legs only reach the yaml's femur range
        lo = m.ranges["femur_range"][0]
        self.assertAlmostEqual(m.target.body_height, lo - m.ranges["zero_femur_height"], places=9)

    def test_limit_guard_lowers_step_height_first_then_step_length(self):
        m = ParameterManager()
        notes = m.request(step_height=0.06, step_length=0.08)
        self.assertLess(m.target.step_height, 0.06)
        self.assertTrue(any("step_height lowered" in n for n in notes))
        self.assertTrue(params.fits(m.target.gait, abs(m.target.step_length), m.target.step_height, m.femur))

    def test_a_step_the_guard_shortened_comes_back_when_there_is_room(self):
        m = ParameterManager()
        m.request(step_height=0.03, body_height=-0.02)                    # low body: the legs cannot lift 30 mm
        low = m.target.step_height
        self.assertLess(low, 0.03)
        m.request(body_height=0.0)                                        # the body goes up again: no new step height asked
        self.assertGreater(m.target.step_height, low)

    def test_a_later_request_does_not_repeat_old_notes_or_clamp_a_reduced_value_back_up(self):
        m = ParameterManager()
        m.request(step_height=0.06, body_height=-0.05)                    # guard takes the step height to 0 at this body height
        notes = m.request(gait="ripple")
        self.assertEqual(len([n for n in notes if "outside" in n]), 0)       # the 0 mm the guard granted is not "out of range"
        self.assertEqual(len([n for n in notes if "ripple" in n]), 1)

    def test_every_accepted_request_fits_the_joint_limits(self):
        rng = random.Random(3)
        m = ParameterManager()
        for _ in range(40):
            m.request(gait=rng.choice(["tripod", "wave"]), step_height=rng.uniform(0, 0.08), step_length=rng.uniform(0, 0.1),
                      speed=rng.uniform(0, 1.5), body_height=rng.uniform(-0.06, 0.04))
            t = m.target
            h = params.femur_height_for(t.body_height, m.ranges)
            self.assertTrue(params.fits(t.gait, abs(t.step_length), t.step_height, h), t)
            self.assertTrue(all(params.fits(t.gait, abs(t.step_length), t.step_height, x) for x in params.height_path(m.femur, h)), t)


class TestEachParameterHasAVisibleEffect(unittest.TestCase):
    """P6: five parameters, each with a visible effect. Measured on the feet over whole gait cycles."""

    def test_1_gait_type_changes_how_many_legs_are_in_the_air(self):
        tri, wav = params.measure(settled(gait="tripod")), params.measure(settled(gait="wave"))
        self.assertEqual((tri["max_swing_legs"], wav["max_swing_legs"]), (3, 1))

    def test_2_step_height_sets_how_high_the_foot_lifts(self):
        for h in (0.011, 0.015):    # 15 mm is the cap in config/gait_params.yaml (M4's finding)
            r = params.measure(settled(step_height=h))
            self.assertAlmostEqual(r["max_lift"], h, delta=0.7 * MM, msg="requested %.0f mm" % (h * 1000))

    def test_3_step_length_sets_the_stride_and_the_body_speed(self):
        short, long_ = params.measure(settled(step_length=0.02)), params.measure(settled(step_length=0.04))
        self.assertAlmostEqual(short["stride"], 0.02, delta=1 * MM)
        self.assertAlmostEqual(long_["stride"], 0.04, delta=1 * MM)
        self.assertAlmostEqual(long_["body_speed"] / short["body_speed"], 2.0, places=6)

    def test_4_speed_sets_the_cycle_rate(self):
        slow, fast = params.measure(settled(speed=0.3)), params.measure(settled(speed=0.6))
        self.assertAlmostEqual(slow["cycle_hz"], 0.3, delta=0.02)
        self.assertAlmostEqual(fast["cycle_hz"], 0.6, delta=0.03)
        self.assertAlmostEqual(fast["body_speed"] / slow["body_speed"], 2.0, places=6)

    def test_5_body_height_moves_the_feet_relative_to_the_body_by_the_same_amount(self):
        a, b = params.measure(settled(body_height=0.0)), params.measure(settled(body_height=-0.015))
        self.assertAlmostEqual(b["stance_z"] - a["stance_z"], 0.015, delta=0.2 * MM)


def _foot_positions(states):
    return {s.name: gait.leg_to_body(s.name, s.foot_leg[0], s.foot_leg[1]) + (s.foot_leg[2],) for s in states}


class TestChangesHappenAtSafeMoments(unittest.TestCase):
    VMAX = 0.6        # m/s: faster than any foot moves in the allowed ranges (the fastest swing is about 0.4 m/s)

    def run_sequence(self, seed, seconds=25.0):
        rng = random.Random(seed)
        m = settled()
        log, prev, flip = [], None, None
        gait_before = m.gait
        for k in range(int(seconds / DT)):
            if k % 100 == 0:                                   # a new random request every 0.5 s
                m.request(gait=rng.choice(["tripod", "wave"]) if rng.random() < 0.2 else m.target.gait,
                          step_height=rng.uniform(0.005, 0.03), step_length=rng.uniform(0.0, 0.06),
                          speed=rng.uniform(0.2, 1.0), body_height=rng.uniform(-0.02, 0.0))
            states = m.step(DT)
            pos = _foot_positions(states)
            if m.gait != gait_before:
                flip = (k, [s.swing for s in states], dict(m.L), dict(m.H))
                gait_before = m.gait
            if prev is not None:
                for n in pos:
                    d = math.dist(pos[n], prev[n])
                    log.append((d / DT, k, n))
            prev = pos
            self.assertTrue(all(s.status == 0 for s in states), "a leg left its joint limits at tick %d" % k)
        return log, flip, m

    def test_no_foot_ever_jumps_while_all_five_parameters_change(self):
        for seed in (1, 2):
            log, _, _ = self.run_sequence(seed)
            worst = max(log)
            self.assertLess(worst[0], self.VMAX, "foot speed %.2f m/s at tick %d (%s), seed %d" % (worst[0], worst[1], worst[2], seed))

    def test_the_check_is_sensitive_changing_the_step_length_in_mid_cycle_without_the_manager_does_jump(self):
        before = _foot_positions(gait.leg_states(0.1, "tripod", 0.02, 0.01, 0.0538))     # early stance, not mid-stance
        after = _foot_positions(gait.leg_states(0.1, "tripod", 0.06, 0.01, 0.0538))
        jump = max(math.dist(before[n], after[n]) for n in before)
        self.assertGreater(jump / DT, self.VMAX)          # a naive change would be a jump the test catches

    def test_step_values_change_only_while_that_leg_stands_in_mid_stance(self):
        m = settled()
        last = {n: (m.L[n], m.H[n]) for n in hexlib.LEG_ORDER}
        m.request(step_length=0.02, step_height=0.01)
        for _ in range(int(3.0 / DT)):
            states = m.step(DT)
            for s in states:
                if (m.L[s.name], m.H[s.name]) != last[s.name]:
                    self.assertFalse(s.swing, "%s took new step values while in the air" % s.name)
                    self.assertAlmostEqual(s.foot_leg[0], hexlib.nominal_foot(s.name, m.femur)[0], delta=0.5 * MM)
                    last[s.name] = (m.L[s.name], m.H[s.name])
        self.assertTrue(m.settled)

    def test_gait_type_changes_only_at_rest_with_all_six_feet_down(self):
        m = settled()
        m.request(gait="wave")
        flip = None
        for _ in range(int(10.0 / DT)):
            states = m.step(DT)
            if flip is None and m.gait == "wave":
                flip = ([s.swing for s in states], dict(m.L), dict(m.H))
        self.assertIsNotNone(flip, "the gait never switched")
        swings, L, H = flip
        # at rest with all six feet down: step length and height are 0 for every leg (the feet stand at the nominal point)
        self.assertTrue(all(v == 0.0 for v in L.values()) and all(v == 0.0 for v in H.values()))
        self.assertTrue(m.settled and params.measure(m)["max_swing_legs"] == 1)   # and walking again, one leg at a time

    def test_the_random_sequences_include_gait_switches_and_still_never_jump(self):
        _, flip, m = self.run_sequence(5, seconds=50.0)
        self.assertIsNotNone(flip)


if __name__ == "__main__":
    unittest.main()
