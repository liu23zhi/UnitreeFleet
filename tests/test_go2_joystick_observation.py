"""Synthetic manual inputs and low-state packets. No SDK or hardware."""
import json
import math
import unittest

from go2_joystick_observation import JoystickObservation


def stick(ly=0., *, lx=0., rx=0., ry=0.):
    return dict(lx=lx, ly=ly, rx=rx, ry=ry, keys=0)


def force(value, **fields):
    return {"topic": "rt/lf/lowstate", "data": dict(foot_force=[value, 30, 40, 35], **fields)}


class JoystickObservationTests(unittest.TestCase):
    def setUp(self):
        self.action = JoystickObservation()

    def test_only_nonzero_inputs_count_and_first_neutral_ends_gesture(self):
        action = self.action
        self.assertFalse(action.observe(force(30), 0.))
        self.assertFalse(action.record_stick(stick(), .01))
        self.assertIsNone(action.report(.02)["first"])
        self.assertTrue(action.record_stick(stick(-.1), .1))
        action.record_stick(stick(-.8, lx=.6), .2)
        action.record_stick(stick(-.2, rx=-.3), .3)
        self.assertFalse(action.expired(.31))
        action.record_stick(stick(), .4)
        action.record_stick(stick(), .5)
        self.assertTrue(action.expired(.5))
        self.assertFalse(action.record_stick(stick(.9), .6))
        self.assertFalse(action.observe(force(2), .6))
        report = action.report(2.)
        self.assertEqual(report["packets"], 3)
        self.assertEqual(report["duration_s"], .3)
        self.assertEqual(report["first"]["ly"], -.1)
        self.assertEqual(report["peak"]["magnitude"], .8)
        self.assertEqual(report["peak"]["linear"], 1.)
        self.assertEqual(report["last"]["rx"], -.3)
        self.assertEqual(report["last"]["ly"], -.2)
        self.assertEqual(report["low_state"]["force_evidence"], "no_data")

    def test_first_cycle_uses_stick_at_reload_and_never_changes(self):
        action = self.action
        action.record_stick(stick(-.12), 1.)
        action.observe(force(42, stamp=3.), 1.01)
        action.observe(force(2, stamp=3.04), 1.05)
        action.record_stick(stick(-.26), 1.10)
        self.assertFalse(action.observe(force(40, stamp=3.04), 1.11))
        self.assertIsNone(action.report(1.11)["first_cycle"])
        action.observe(force(44, stamp=3.12), 1.13)
        action.record_stick(stick(-.6), 1.20)
        action.observe(force(3, stamp=3.2), 1.21)
        action.observe(force(42, stamp=3.25), 1.26)
        action.record_stick(stick(), 1.3)
        report = action.report(1.4)
        self.assertEqual(report["peak"]["magnitude"], .6)
        self.assertEqual(report["first_cycle"]["stick"]["ly"], -.26)
        self.assertEqual(report["first_cycle"]["elapsed_s"], .13)
        self.assertEqual(report["low_state"]["unload_reload_cycles"], [2, 0, 0, 0])

    def test_timeout_cannot_join_gestures_or_complete_an_old_cycle(self):
        action = self.action
        action.record_stick(stick(.2), 2.)
        action.observe(force(42), 2.1)
        action.record_stick(stick(.3), 2.2)
        action.observe(force(0), 2.45)
        self.assertTrue(action.expired(2.56))
        self.assertFalse(action.observe(force(42), 2.57))
        self.assertFalse(action.record_stick(stick(.8), 2.58))
        self.assertEqual(action.report(8.)["duration_s"], .2)
        self.assertIsNone(action.report(8.)["first_cycle"])
        next_action = JoystickObservation()
        next_action.record_stick(stick(.8), 2.58)
        next_action.observe(force(42), 2.60)
        self.assertIsNone(next_action.report(2.65)["first_cycle"])

    def test_missing_motion_and_uninterrupted_support_are_different(self):
        for load, expected in (([0]*4, "unsupported"), ([30]*4, "loaded_no_cycle")):
            action = JoystickObservation()
            for i in range(8):
                action.record_stick(stick(-.1), .1*i)
                action.observe({"data": {"foot_force": load}}, .1*i+.02)
            result = action.report(.8)
            self.assertEqual(result["low_state"]["force_evidence"], expected)
            self.assertIsNone(result["first_cycle"])

    def test_invalid_input_and_queued_old_feedback_do_not_change_snapshots(self):
        action = self.action
        for packet in (None, {}, stick(math.inf), stick(math.nan), stick(1.1), stick(True), stick("private")):
            self.assertFalse(action.record_stick(packet, .1))
        packet = dict(stick(-.3), user="private", connection="private")
        action.record_stick(packet, .2)
        self.assertFalse(action.record_stick(stick(.9), .15))
        self.assertFalse(action.observe(force(32), .19))
        self.assertFalse(action.observe(dict(force(32), topic="rt/lf/sportmodestate"), .22))
        self.assertFalse(action.observe({"data": {"topic": "rt/lf/sportmodestate", "mode": 3}}, .22))
        action.observe(force(32, note="private"), .23)
        self.assertFalse(action.record_stick(stick(.7), .21))
        packet["ly"] = -.9
        action.report(.25)["first"]["ly"] = .8
        report = action.report(.25)
        self.assertEqual(report["packets"], 1)
        self.assertEqual(report["low_state"]["samples"], 1)
        self.assertEqual(report["first"]["ly"], -.3)
        self.assertNotIn("private", json.dumps(report, allow_nan=False))
