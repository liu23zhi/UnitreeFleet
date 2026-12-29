"""Stationary, stale and interrupted samples for the double-Go2 odometry monitor."""
import json
import math
import unittest

from fleet_mcp import ToolError
from pair_travel import PairTravel


class PairTravelTests(unittest.TestCase):
    def setUp(self):
        self.move = PairTravel(("a", "b"), "a", -.10, 0.)

    def tick(self, t, a=0., b=0., *, lateral=0., turn=0., first_stamp=None, second_stamp=None):
        poses = {"a": (2., 1.+a, math.pi/2), "b": (1.4-lateral, 1.+b, math.pi/2 + turn)}
        stamps = {"a": t if first_stamp is None else first_stamp,
                  "b": t if second_stamp is None else second_stamp}
        self.move.observe(poses, stamps, t)

    def begin(self):
        for t in (0., .05, .10, .15, .21):
            self.tick(t)
        self.assertEqual(self.move.phase, "driving")

    def approach(self):
        self.begin()
        for t, d in ((.26, -.025), (.31, -.05), (.36, -.08)):
            self.tick(t, d, d)
        self.assertEqual(self.move.phase, "driving")

    def brake(self):
        self.approach()
        self.tick(.41, -.09, -.09)
        self.assertEqual(self.move.phase, "settling")

    def test_delayed_departure_both_directions_and_independent_headings(self):
        # Freeze the reference's departure frame even across the ±pi seam.
        # Use different body headings and a 50 ms lag for the second device.
        for reference in ("a", "b"):
            for heading in (0., math.radians(-37), math.pi-.003):
                for target in (-.10, -.04, .04, .10):
                    with self.subTest(reference=reference, heading=heading, target=target):
                        travel = PairTravel(("a", "b"), reference, target, 0.)
                        c, s = math.cos(heading), math.sin(heading)
                        phases = []
                        for i in range(100):
                            t = i * .05
                            poses = {}
                            for rid in travel.ids:
                                peer = rid != reference
                                elapsed = t - travel.started if travel.started is not None else 0.
                                along = max(0., elapsed - (.45 if peer else .40)) * .06
                                forward = math.copysign(min(along, abs(target)), target)
                                left = .7 * peer + (.002 if along else 0.)
                                yaw = heading + math.radians(4 * peer + (.5 if along else 0.))
                                poses[rid] = (2 + c*forward - s*left, 1 + s*forward + c*left,
                                              math.remainder(yaw, math.tau))
                            travel.observe(poses, {"a": t, "b": t}, t)
                            if not phases or travel.phase != phases[-1]:
                                phases.append(travel.phase)
                            if travel.phase == "completed":
                                break
                        self.assertEqual(phases, ["measuring", "driving", "settling", "completed"])
                        for measured in travel.measured.values():
                            self.assertAlmostEqual(measured["forward_m"], target)
                            self.assertAlmostEqual(measured["left_m"], .002)
                            self.assertAlmostEqual(measured["yaw_deg"], .5)

    def test_poll_elapsed_alone_cannot_prove_stationarity(self):
        self.tick(0.)
        self.tick(.10, first_stamp=.02, second_stamp=.02)
        self.tick(.21, first_stamp=.07, second_stamp=.07)
        self.assertEqual(self.move.phase, "measuring")
        self.tick(.28, first_stamp=.21, second_stamp=.21)
        self.assertEqual(self.move.phase, "driving")

    def test_queued_pre_command_motion_cannot_simulate_breakaway(self):
        self.move = PairTravel(("a", "b"), "a", -.04, 0.)
        for t, stamp in ((0., 0.), (.15, .10), (.30, .21)):
            self.tick(t, first_stamp=stamp, second_stamp=stamp)
        self.assertEqual(self.move.phase, "driving")
        with self.assertRaisesRegex(ToolError, "起步前"):
            self.tick(.35, -.03, -.03, first_stamp=.25, second_stamp=.25)

    def test_valid_bounds_and_distinct_pair(self):
        for target in (-.101, -.039, 0., .039, .101, math.nan, True, "-0.1"):
            with self.subTest(target=target), self.assertRaises(ToolError):
                PairTravel(("a", "b"), "a", target, 0.)
        for ids in (("a", "a"), ("a",), ("b", "c")):
            with self.subTest(ids=ids), self.assertRaises(ToolError):
                PairTravel(ids, "a", -.1, 0.)

    def test_rocking_about_the_first_pose_never_establishes_departure(self):
        self.tick(0.)
        with self.assertRaisesRegex(ToolError, "起步前"):
            for i in range(1, 27):
                d = (-1)**i * .005
                self.tick(.05*i, d, d)
                self.assertEqual(self.move.phase, "measuring")

    def test_single_advance_spike_does_not_renew_progress_watchdog(self):
        self.begin()
        with self.assertRaisesRegex(ToolError, "停滞"):
            for i in range(1, 22):
                d = -.009 if i == 18 else 0.
                self.tick(.21 + i*.05, d, d)
        self.assertEqual(self.move.progress_at, {"a": .21, "b": .21})
        self.assertEqual(self.move.failure_code, "no_movement")

    def test_one_robot_stalls_after_departure_before_skew_limit(self):
        self.begin()
        with self.assertRaisesRegex(ToolError, "停滞"):
            for i in range(1, 31):
                a = -min(i*.0025, .033)
                self.tick(.21 + i*.05, a, max(a, -.0125))
        self.assertGreater(self.move.progress_at["a"], self.move.progress_at["b"])
        self.assertGreater(self.move.best["b"], 0.)
        self.assertEqual((self.move.failure_code, self.move.failure_robot_id), ("stalled", "b"))

    def test_slow_progress_cannot_extend_total_drive_deadline(self):
        self.begin()
        with self.assertRaisesRegex(ToolError, "定距超时"):
            for i in range(1, 52):
                self.tick(.21+i*.05, -.001*i, -.001*i)
        self.assertEqual(self.move.failure_code, "drive_timeout")

    def test_repeated_packet_cannot_confirm_a_progress_spike(self):
        self.begin()
        self.tick(.26, -.009, -.009)
        self.tick(.31, -.009, -.009, second_stamp=.26)
        self.assertGreater(self.move.progress_at["a"], .21)
        self.assertEqual(self.move.progress_at["b"], .21)

    def test_fresh_leader_brakes_immediately_even_if_peer_has_no_new_pose(self):
        self.approach()
        self.tick(.41, -.09, -.08, second_stamp=.36)
        self.assertEqual(self.move.phase, "settling")
        self.assertAlmostEqual(self.move.measured["a"]["forward_m"], -.09)

    def test_fresh_peer_jump_is_not_masked_by_repeated_leader_sample(self):
        self.begin()
        with self.assertRaisesRegex(ToolError, "跳变"):
            self.tick(.26, b=-.04, first_stamp=.21)

    def test_reordered_conflicting_future_and_stale_samples_stop_motion(self):
        for args in (dict(t=.31, second_stamp=.25), dict(t=.31, b=-.005, second_stamp=.26),
                     dict(t=.31, first_stamp=.32), dict(t=.42, first_stamp=.26, second_stamp=.26),
                     dict(t=.50), dict(t=.31, first_stamp=math.nan), dict(t=.25)):
            with self.subTest(args=args), self.assertRaises(ToolError):
                self.move = PairTravel(("a", "b"), "a", -.10, 0.)
                self.begin()
                self.tick(.26)
                self.tick(**args)

    def test_reverse_after_progress_stops_before_crossing_departure(self):
        self.approach()
        with self.assertRaisesRegex(ToolError, "方向"):
            self.tick(.41, -.06, -.06)
        self.assertEqual(self.move.failure_code, "reversed")
        self.assertAlmostEqual(self.move.measured["a"]["peak_progress_m"], .08)
        self.assertAlmostEqual(self.move.measured["a"]["rollback_m"], .02)

    def test_raw_lateral_and_yaw_limits_apply_before_rounding(self):
        self.begin()
        with self.assertRaisesRegex(ToolError, "超限"):
            self.tick(.26, lateral=.03004)
        self.assertEqual((self.move.failure_code, self.move.failure_robot_id), ("lateral_drift", "b"))
        self.move = PairTravel(("a", "b"), "a", -.10, 0.)
        self.begin()
        self.tick(.26, turn=math.radians(3))
        with self.assertRaisesRegex(ToolError, "超限"):
            self.tick(.31, turn=math.radians(5.004))
        self.assertEqual((self.move.failure_code, self.move.failure_robot_id), ("yaw_drift", "b"))

    def test_inter_robot_gap_reports_both_peaks_at_the_failure_sample(self):
        self.begin()
        with self.assertRaisesRegex(ToolError, "行程差"):
            self.tick(.26, -.031, 0.)
        report = self.move.report({"a": 1, "b": 1})
        self.assertEqual(report["failure_code"], "progress_gap")
        self.assertIsNone(report["failure_robot_id"])
        self.assertAlmostEqual(report["progress_gap_m"], .031)
        self.assertAlmostEqual(report["robots"]["a"]["peak_progress_m"], .031)
        self.assertEqual(report["robots"]["b"]["peak_progress_m"], 0.)

    def test_delayed_samples_do_not_shorten_post_brake_stability_window(self):
        self.brake()
        for t, stamp in ((.46, .46), (.61, .56), (.76, .63), (.87, .74)):
            self.tick(t, -.095, -.095, first_stamp=stamp, second_stamp=stamp)
        self.assertEqual(self.move.phase, "settling")
        self.tick(.92, -.095, -.095, first_stamp=.87, second_stamp=.87)
        self.assertEqual(self.move.phase, "completed")

    def test_transient_overshoot_cannot_be_hidden_by_rebound(self):
        self.brake()
        with self.assertRaisesRegex(ToolError, "偏离目标"):
            self.tick(.46, -.12, -.12)
        self.assertEqual(self.move.failure_code, "overshoot")
        self.assertAlmostEqual(self.move.measured["b"]["peak_progress_m"], .12)

    def short_approach(self, direction):
        self.move = PairTravel(("a", "b"), "a", direction*.05, 0., min_brake_observation_s=.65)
        self.begin()
        for t, a, b in ((.26, .015, .010), (.31, .0341, .0235), (.36, .0414, .0268)):
            self.tick(t, direction*a, direction*b)
        self.assertEqual(self.move.phase, "settling")
        for t in (.46, .56, .66):
            self.tick(t, direction*.0414, direction*.0268)

    def test_field_shaped_rollback_below_limit_still_fails_if_final_travel_is_short(self):
        # Replay the displayed positions with synthetic sample times. The
        # displayed 4.14 -> 2.65 cm is just 1.49 cm below the peak.
        self.short_approach(-1)
        self.tick(.76, -.0265, -.0218)
        self.assertEqual(self.move.phase, "settling")
        with self.assertRaisesRegex(ToolError, "偏离目标"):
            for t in (.86, .96, 1.06, 1.17):
                self.tick(t, -.0265, -.0218)
        report = self.move.report({"a": 7, "b": 7})
        self.assertEqual(report["phase"], "failed")
        self.assertEqual(report["failure_code"], "settled_off_target")
        self.assertAlmostEqual(report["progress_gap_m"], .0047)
        for rid, peak, rollback in (("a", .0414, .0149), ("b", .0268, .005)):
            self.assertAlmostEqual(report["robots"][rid]["peak_progress_m"], peak)
            self.assertAlmostEqual(report["robots"][rid]["rollback_m"], rollback)

    def test_unrounded_braking_threshold_in_both_directions(self):
        for direction in (-1, 1):
            with self.subTest(direction=direction):
                self.short_approach(direction)
                self.tick(.76, direction*.02641, direction*.0218)
                self.assertEqual(self.move.phase, "settling")
                before = self.move.measured["a"]
                self.assertAlmostEqual(before["rollback_m"], .01499)
                with self.assertRaisesRegex(ToolError, "回弹"):
                    self.tick(.81, direction*.02639, direction*.0218)
                report = self.move.report({"a": 4, "b": 4})
                after = report["robots"]["a"]
                self.assertEqual(before["forward_m"], after["forward_m"])
                self.assertAlmostEqual(after["rollback_m"], .01501)
                self.assertAlmostEqual(after["peak_progress_m"], .0414)
                self.assertEqual(report["failure_code"], "brake_rebound")
                self.assertEqual(report["failure_robot_id"], "a")
                with self.assertRaisesRegex(ToolError, "回弹"):
                    self.tick(.89, direction*.05, direction*.05)
                self.assertEqual(report, self.move.report({"a": 4, "b": 4}))

    def test_late_rebound_after_initial_stationarity_is_caught(self):
        self.move = PairTravel(("a", "b"), "a", -.10, 0., min_brake_observation_s=.65)
        self.brake()
        for t in (.46, .56, .66, .76, .87):
            self.tick(t, -.09, -.09)
        self.assertEqual(self.move.phase, "settling")
        with self.assertRaisesRegex(ToolError, "回弹"):
            self.tick(.91, -.09, -.074)
        self.assertEqual((self.move.failure_code, self.move.failure_robot_id), ("brake_rebound", "b"))

    def test_both_source_stamps_must_cover_extended_brake_observation(self):
        self.move = PairTravel(("a", "b"), "a", -.10, 0., min_brake_observation_s=.65)
        self.brake()
        for t in (.46, .56, .66, .76, .87, .96, 1.05):
            self.tick(t, -.09, -.09)
        self.assertEqual(self.move.phase, "settling")
        self.tick(1.06, -.09, -.09, second_stamp=1.05)
        self.assertEqual(self.move.phase, "settling")
        self.tick(1.07, -.09, -.09, first_stamp=1.06, second_stamp=1.06)
        self.assertEqual(self.move.phase, "completed")
        self.assertIsNone(self.move.failure_code)

    def test_brake_window_cannot_relax_or_extend_existing_bounds(self):
        for seconds in (.39, 1.21, None, math.inf, math.nan, True):
            with self.subTest(seconds=seconds), self.assertRaises(ToolError):
                PairTravel(("a", "b"), "a", -.10, 0., min_brake_observation_s=seconds)
        self.move = PairTravel(("a", "b"), "a", -.10, 0., min_brake_observation_s=1.2)
        self.brake()
        with self.assertRaisesRegex(ToolError, "稳定反馈"):
            for i in range(1, 26):
                t = .41 + i*.05
                self.tick(t, -.09, -.09, second_stamp=t-.02)
        self.assertEqual(self.move.failure_code, "settling_timeout")

    def test_nonfinite_fields_never_enter_report(self):
        self.begin()
        with self.assertRaises(ToolError):
            self.tick(.26, a=math.inf)
        report = self.move.report({"a": math.nan, "b": math.inf})
        self.assertEqual(report["failure_code"], "invalid_pose")
        self.assertEqual(report["drive_packets"], {"a": None, "b": None})
        json.dumps(report, allow_nan=False)

    def test_report_is_a_snapshot_of_each_robot_and_submission_counts(self):
        self.approach()
        counts = {"a": 2, "b": 3}
        report = self.move.report(counts)
        counts["a"] += 1
        report["robots"]["a"]["forward_m"] = 0.
        self.assertEqual(report["drive_packets"], {"a": 2, "b": 3})
        self.assertEqual(self.move.measured["a"]["forward_m"], -.08)

    def test_post_braking_motion_and_lagging_peer_are_not_success(self):
        self.brake()
        with self.assertRaisesRegex(ToolError, "稳定反馈"):
            for i in range(1, 26):
                d = -.10 + (-1)**i * .005
                self.tick(.41+i*.05, d, d)
        self.move = PairTravel(("a", "b"), "a", -.10, 0.)
        self.approach()
        self.tick(.41, -.09, -.08)
        with self.assertRaisesRegex(ToolError, "偏离目标"):
            for i in range(1, 12):
                self.tick(.41+i*.05, -.10, -.08)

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
