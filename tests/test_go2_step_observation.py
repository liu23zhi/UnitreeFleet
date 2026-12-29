"""Synthetic SDK callbacks. No robot, credentials or networking required."""
import json
import math
import unittest

from go2_step_observation import StepObservation


LOAD = (35, 28, 41, 29)
LOW = (0, 28, 41, 29)
SPORT = "rt/lf/sportmodestate"
LOW_STATE = "rt/lf/lowstate"


def sample(forces, **fields):
    return {"data": dict(foot_force=list(forces), **fields)}


class StepObservationTests(unittest.TestCase):
    def setUp(self):
        self.step = StepObservation()

    def test_missing_data_and_zero_velocity_are_distinct(self):
        for bad in (None, {}, {"data": None}, {"data": {"error": "private failure"}}):
            self.assertFalse(self.step.observe(bad, .1))
        report = self.step.report(1.)
        self.assertEqual(report["samples"], 0)
        self.assertEqual(report["force_evidence"], "no_data")
        self.assertIsNone(report["force_min_raw"])
        self.assertIsNone(report["force_max_raw"])
        for field in ("age_s", "mode", "gait_type", "unload_reload_cycles", "max_body_speed_mps"):
            self.assertIsNone(report[field])
        self.assertTrue(self.step.observe({"data": {"mode": 0, "velocity": [0., 0., .8]}}, .2))
        report = self.step.report(.5)
        self.assertEqual(report["mode"], 0)
        self.assertEqual(report["max_body_speed_mps"], 0.)
        self.assertEqual(report["age_s"], .3)
        self.assertEqual(report["force_samples"], 0)
        self.assertIsNone(report["unload_reload_cycles"])

    def test_independent_load_cycles_with_hysteresis_and_raw_units(self):
        for i, forces in enumerate((LOW, LOAD, (5, 30, 5, 30), (4, 30, 9, 30),
                                    (18, 30, 20, 30), LOAD, LOW, LOAD)):
            self.assertTrue(self.step.observe(sample(forces), .05 * i))
        report = self.step.report(.5)
        self.assertEqual(report["force_thresholds_raw"], {"low_max": 5, "loaded_min": 20})
        self.assertEqual(report["unload_reload_cycles"], [2, 0, 1, 0])
        self.assertEqual(report["force_samples"], 8)
        self.assertEqual(report["source_stamped_samples"], 0)
        self.assertEqual(report["force_evidence"], "cycle_observed")
        self.assertEqual(report["force_min_raw"], [0, 28, 5, 29])
        self.assertEqual(report["force_max_raw"], [35, 30, 41, 30])

    def test_body_motion_without_unloading_cannot_count_as_a_cycle(self):
        self.step.observe(sample(LOAD, mode=1, gait_type=0, velocity=[-.3, .4, .6]), 0.)
        self.step.observe(sample((10, 19, 24, 45), mode=2, gait_type=1, velocity=[.12, 0., 0.]), .1)
        self.step.observe(sample(LOAD, foot_raise_height=.8, foot_speed_body=[1.] * 12), .2)
        report = self.step.report(.2)
        self.assertEqual((report["mode"], report["gait_type"]), (2, 1))
        self.assertAlmostEqual(report["max_body_speed_mps"], .5)
        self.assertEqual(report["unload_reload_cycles"], [0, 0, 0, 0])
        self.assertEqual(report["force_evidence"], "insufficient_coverage")

    def test_same_number_of_idle_mode_packets_can_mean_different_force_evidence(self):
        for loads, expected in ((None, "no_data"), ([0]*4, "unsupported"),
                                ([1, 5, 8, 19], "unsupported"), (LOAD, "loaded_no_cycle")):
            with self.subTest(loads=loads):
                step = StepObservation()
                for i in range(65):
                    data = dict(mode=0, gait_type=0)
                    if loads is not None:
                        data["foot_force"] = loads
                    self.assertTrue(step.observe({"topic": SPORT, "data": data}, i*.02))
                report = step.report(3.)
                self.assertEqual(report["samples"], 65)
                self.assertEqual(report["force_evidence"], expected)
                self.assertEqual(report["force_samples"], 0 if loads is None else 65)
                self.assertEqual(report["zero_force_samples"], 65 if loads == [0]*4 else 0)
                self.assertEqual(report["loaded_force_samples"], 65 if loads == LOAD else 0)
                self.assertEqual(report["longest_loaded_span_s"], 1.28 if loads == LOAD else 0.)
                self.assertEqual(report["force_min_raw"], None if loads is None else list(loads))
                self.assertEqual(report["force_max_raw"], report["force_min_raw"])
                self.assertEqual(report["unload_reload_cycles"], None if loads is None else [0]*4)

    def test_lowstate_and_sport_are_independent_and_cannot_complete_each_others_cycle(self):
        sport, low = StepObservation(), StepObservation()
        for i, force in enumerate((LOAD, LOW, LOAD)):
            self.assertTrue(low.observe(dict(sample(force), topic=LOW_STATE), i*.05))
            self.assertTrue(sport.observe(dict(sample([0]*4, mode=0, gait_type=0), topic=SPORT), i*.05))
        self.assertEqual(low.report(.1)["force_evidence"], "cycle_observed")
        self.assertEqual(low.report(.1)["unload_reload_cycles"], [1, 0, 0, 0])
        self.assertIsNone(low.report(.1)["mode"])
        self.assertIsNone(low.report(.1)["gait_type"])
        self.assertIsNone(low.report(.1)["max_body_speed_mps"])
        self.assertEqual(sport.report(.1)["force_evidence"], "unsupported")
        self.assertEqual(sport.report(.1)["force_max_raw"], [0]*4)

        self.step.observe(dict(sample(LOAD), topic=SPORT), 0.)
        self.step.observe(dict(sample(LOW), topic=SPORT), .1)
        self.assertFalse(self.step.observe(dict(sample([90]*4), topic=LOW_STATE), .2))
        self.step.observe(dict(sample(LOAD), topic=SPORT), .3)
        report = self.step.report(.3)
        self.assertEqual(report["force_evidence"], "insufficient_coverage")
        self.assertEqual(report["force_max_raw"], list(LOAD))
        self.assertAlmostEqual(report["longest_loaded_span_s"], .1)
        self.assertEqual(report["unload_reload_cycles"], [0]*4)

    def test_coverage_needs_both_clocks_and_cannot_grow_while_waiting(self):
        for t, stamp in ((0., 1.), (.15, 1.04), (.30, 1.08)):
            self.step.observe(sample(LOAD, stamp=stamp), t)
        self.assertFalse(self.step.observe(sample(LOAD, stamp=1.08), .39))
        self.assertEqual(self.step.report(.40)["force_evidence"], "insufficient_coverage")
        self.assertAlmostEqual(self.step.report(.40)["longest_loaded_span_s"], .08)
        for t, stamp in ((.45, 1.27), (.60, 1.35)):
            self.step.observe(sample(LOAD, stamp=stamp), t)
        self.assertEqual(self.step.report(10.)["force_evidence"], "loaded_no_cycle")
        self.assertAlmostEqual(self.step.report(10.)["longest_loaded_span_s"], .35)

    def test_short_segments_are_never_added_across_gaps_or_zero_frames(self):
        for boundary in ("receive", "source", "zeros", "missing", "clock"):
            with self.subTest(boundary=boundary):
                step = StepObservation()
                for i in range(3):
                    step.observe(sample(LOW if i == 2 else LOAD, stamp=1.+i*.1), .1*i)
                if boundary == "zeros":
                    step.observe(sample([0]*4, stamp=1.25), .25)
                if boundary == "missing":
                    step.observe({"data": {"mode": 0, "stamp": 1.25}}, .25)
                for i in range(3):
                    stamp = (2. if boundary == "source" else 1.3) + .1*i
                    now = (1. if boundary == "receive" else .3) + .1*i
                    packet = sample(LOAD) if boundary == "clock" else sample(LOAD, stamp=stamp)
                    self.assertTrue(step.observe(packet, now))
                report = step.report(2.)
                self.assertEqual(report["loaded_force_samples"], 6)
                self.assertEqual(report["force_evidence"], "insufficient_coverage")
                self.assertAlmostEqual(report["longest_loaded_span_s"], .2)
                self.assertEqual(report["unload_reload_cycles"], [0]*4)

    def test_two_isolated_frames_do_not_establish_coverage(self):
        self.step.observe(sample(LOAD), 0.)
        self.step.observe(sample(LOAD), .30)
        self.assertEqual(self.step.report(.30)["force_evidence"], "insufficient_coverage")
        self.step.observe(sample(LOAD), .35)
        self.assertEqual(self.step.report(.35)["force_evidence"], "loaded_no_cycle")

    def test_zero_vector_or_missing_force_breaks_partial_cycle(self):
        for gap in (sample([0]*4), sample([2]*4), sample([1, 2]), {"data": {"mode": 1}}):
            step = StepObservation()
            for i, packet in enumerate((sample(LOAD), sample(LOW), gap, sample(LOAD))):
                step.observe(packet, .04 * i)
            self.assertEqual(step.report(.2)["unload_reload_cycles"], [0, 0, 0, 0])

    def test_source_replay_does_not_renew_age_or_complete_a_cycle(self):
        def stamped(nsec, force):
            return sample(force, header={"stamp": {"sec": 8, "nanosec": nsec}})

        self.assertTrue(self.step.observe(stamped(1, LOAD), .1))
        self.assertTrue(self.step.observe(stamped(2, LOW), .2))
        for stale in (stamped(2, LOAD), stamped(1, LOAD)):
            self.assertFalse(self.step.observe(stale, .3))
        report = self.step.report(.4)
        self.assertEqual(report["age_s"], .2)
        self.assertEqual(report["source_stamped_samples"], 2)
        self.assertEqual(report["unload_reload_cycles"], [0]*4)
        self.assertTrue(self.step.observe(stamped(3, LOAD), .41))
        self.assertEqual(self.step.report(.5)["unload_reload_cycles"], [1, 0, 0, 0])

    def test_receipt_and_source_gaps_reset_without_losing_the_new_load(self):
        for dt, source_dt in ((1., .05), (.05, 1.)):
            step = StepObservation()
            step.observe(sample(LOAD, stamp=1.), 0.)
            step.observe(sample(LOW, stamp=1.05), .05)
            for i, force in enumerate((LOAD, LOW, LOAD)):
                step.observe(sample(force, stamp=1.05+source_dt+i*.05), .05+dt+i*.05)
            self.assertEqual(step.report(2.)["unload_reload_cycles"], [1, 0, 0, 0])

    def test_stamped_and_unstamped_intervals_cannot_be_stitched_together(self):
        self.step.observe(sample(LOAD, stamp=1.0), .1)
        self.step.observe(sample(LOW, stamp=1.1), .2)
        self.step.observe(sample(LOAD), .3)
        self.step.observe(sample(LOW), .4)
        self.step.observe(sample(LOAD, stamp=1.2), .5)
        report = self.step.report(.5)
        self.assertEqual(report["unload_reload_cycles"], [0]*4)
        self.assertEqual(report["source_stamped_samples"], 3)

    def test_all_zero_history_and_invalid_stamps_cannot_create_a_load_cycle(self):
        for i in range(5):
            self.step.observe(sample([0]*4, stamp=1.0 + i*.05), i*.05)
        self.step.observe(sample(LOAD, stamp=1.25), .25)
        self.assertFalse(self.step.observe(sample(LOW, stamp={"sec": 1, "nanosec": 10**9}), .30))
        self.assertFalse(self.step.observe(sample(LOW, stamp=1.25), .31))
        self.step.observe(sample(LOAD, stamp=1.35), .35)
        self.assertEqual(self.step.report(.4)["unload_reload_cycles"], [0]*4)

    def test_invalid_or_older_input_cannot_expose_payload_or_poison_json(self):
        self.step.observe(sample(LOAD, mode=3, gait_type=1, velocity=(.1, 0)), .5)
        for old in (-1., .4, .5, float("inf"), float("nan"), None, True):
            self.assertFalse(self.step.observe(sample(LOW), old))
        for bad in (math.inf, math.nan, 10**500, "private", None, True):
            self.step.observe(sample((bad, 25, 25, 25), mode=bad, gait_type=bad,
                                     velocity=[bad, .2, .3], error="private"), .6)
        report = self.step.report(math.nan)
        self.assertEqual(report["samples"], 1)
        self.assertEqual(report["mode"], 3)
        self.assertEqual(report["gait_type"], 1)
        self.assertEqual(report["max_body_speed_mps"], .1)
        self.assertNotIn("private", json.dumps(report, allow_nan=False))

    def test_inputs_and_snapshots_are_not_retained_by_reference(self):
        packet = sample(LOAD, stamp=10., mode=1)
        self.step.observe(packet, .1)
        packet["data"]["mode"] = 4
        packet["data"]["foot_force"][0] = 0
        previous = self.step.report(.2)
        previous["unload_reload_cycles"][0] = 9
        previous["force_min_raw"][0] = 1
        previous["force_max_raw"][1] = 99
        self.assertEqual(self.step.report(.3)["mode"], 1)
        self.assertEqual(self.step.report(.3)["unload_reload_cycles"], [0]*4)
        self.assertEqual(self.step.report(.3)["force_min_raw"], list(LOAD))
        self.assertEqual(self.step.report(.3)["force_max_raw"], list(LOAD))
