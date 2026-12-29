"""Stationary, stale and interrupted samples for the double-Go2 odometry monitor."""
import math
import unittest

from fleet_mcp import ToolError
from pair_travel import PairTravel


class PairTravelTests(unittest.TestCase):
    def setUp(self):
        self.move = PairTravel(("a", "b"), "a", -.10, 0.)

    def tick(self, t, a=0., b=0., *, lateral=0., turn=0., second_stamp=None):
        poses = {"a": (2., 1.+a, math.pi/2), "b": (1.4-lateral, 1.+b, math.pi/2 + turn)}
        self.move.observe(poses, {"a": t, "b": t if second_stamp is None else second_stamp}, t)

    def begin(self):
        for t in (0., .05, .10, .15, .21):
            self.tick(t)
        self.assertEqual(self.move.phase, "driving")

    def test_fixed_start_axes_and_first_to_brake(self):
        self.begin()
        for t, d in ((.27, -.025), (.34, -.055), (.42, -.075), (.50, -.09)):
            self.tick(t, d, d+.01, lateral=.005)
        self.assertEqual(self.move.phase, "settling")
        self.assertAlmostEqual(self.move.measured["b"]["left_m"], .005)
        for i in range(10):
            self.tick(.55+.05*i, -.10, -.092)
        self.assertEqual(self.move.phase, "completed")

    def test_no_automatic_reversal_or_success_for_overshoot(self):
        self.begin()
        for i in range(4):
            self.tick(.26+.05*i, -.025*(i+1), -.025*(i+1))
        with self.assertRaisesRegex(ToolError, "偏离目标"):
            for i in range(10):
                self.tick(.5+.05*i, -.12, -.12)

    def test_repeated_or_out_of_sync_data_cannot_establish_departure(self):
        self.tick(0.)
        self.tick(.1, second_stamp=0.)
        self.assertEqual(self.move.phase, "measuring")
        with self.assertRaisesRegex(ToolError, "不同步"):
            self.tick(.2, second_stamp=0.)

    def test_reverse_jump_lateral_and_turn_stop_the_pair(self):
        for kwargs in (dict(a=.02), dict(b=-.04), dict(lateral=.031), dict(a=float("nan"))):
            with self.subTest(**kwargs), self.assertRaises(ToolError):
                self.move = PairTravel(("a", "b"), "a", -.10, 0.)
                self.begin()
                self.tick(.26, **kwargs)
        self.move = PairTravel(("a", "b"), "a", -.10, 0.)
        self.begin()
        self.tick(.26, turn=math.radians(3))
        with self.assertRaisesRegex(ToolError, "超限"):
            self.tick(.31, turn=math.radians(6))
