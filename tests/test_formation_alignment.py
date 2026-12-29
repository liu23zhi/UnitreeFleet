import asyncio
import logging
import math
import os
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock, patch

import numpy as np

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import QApplication

with patch("logging.handlers.RotatingFileHandler",
           return_value=logging.NullHandler()):
    from backend import (
        ROBOT_TYPE_GO2, STATUS_CONNECTED, RobotInfo, RobotManager,
        _FORMATION_CRUISE_SPEED_MPS, _FORMATION_JOYSTICK_YAW_RATE_RAD_S,
    )
from formation_layout import FormationSlot, plan_column_transition
from go2_avoidance import AvoidanceState
from unitree_webrtc_connect.constants import RTC_TOPIC, SPORT_CMD

from test_relative_position_backend import _FakeRobot


class FormationAlignmentTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.manager = RobotManager()
        self.ids = ["reference", "follower"]
        self.robots = {}
        for rid in self.ids:
            robot = RobotInfo(rid, rid, ROBOT_TYPE_GO2)
            robot.status = STATUS_CONNECTED
            robot.conn = _FakeRobot(rid)
            self.manager.robots[rid] = robot
            self.robots[rid] = robot
        self.manager.set_ground_alignment(
            "reference",
            {"reference": (0.0, 0.0, 0.0, 0.0),
             "follower": (0.0, 1.0, 0.0, 0.0)},
            {"reference": "odom", "follower": "odom"},
        )

    def tearDown(self):
        self.manager.shutdown()
        self.manager._thread.join(timeout=3)

    def _wait_for_subscriptions(self):
        topic = RTC_TOPIC["LIDAR_LOCALIZATION_ODOM"]
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            if all(topic in robot.conn.datachannel.pub_sub.subscriptions
                   for robot in self.robots.values()):
                return
            time.sleep(0.01)
        self.fail("formation telemetry subscriptions did not start")

    def _publish_pose(self, robot_id, x=0.0, y=0.0, yaw=0.0):
        callback = self.robots[robot_id].conn.datachannel.pub_sub.subscriptions.get(
            RTC_TOPIC["LIDAR_LOCALIZATION_ODOM"])
        if callback is None:  # The stop path already detached this topic.
            return
        callback({"header": {"frame_id": "odom"}, "pose": {"pose": {
            "position": {"x": x, "y": y, "z": 0.0},
            "orientation": {
                "x": 0.0, "y": 0.0,
                "z": math.sin(yaw / 2), "w": math.cos(yaw / 2),
            },
        }}})

    def _wireless(self, robot_id):
        entries = self.robots[robot_id].conn.datachannel.pub_sub.published
        return [data for topic, data, *_ in entries
                if topic == RTC_TOPIC["WIRELESS_CONTROLLER"]]

    def _moves(self, robot_id):
        # Decode the virtual-controller payloads back to body-frame command
        # units so the existing closed-loop assertions exercise the new channel.
        result = []
        for data in self._wireless(robot_id):
            result.append({
                "x": data.get("ly", 0.0) * _FORMATION_CRUISE_SPEED_MPS,
                "y": -data.get("lx", 0.0) * _FORMATION_CRUISE_SPEED_MPS,
                "z": -data.get("rx", 0.0) * _FORMATION_JOYSTICK_YAW_RATE_RAD_S,
            })
        return result

    def _sport_moves(self, robot_id):
        entries = self.robots[robot_id].conn.datachannel.pub_sub.published
        return [data for topic, data, *_ in entries
                if (topic == RTC_TOPIC["SPORT_MOD"]
                    and data["header"]["identity"]["api_id"] == SPORT_CMD["Move"])]

    def _wait_until(self, predicate, *, reference=(0.0, 0.0, 0.0),
                    follower=(0.0, 0.0, 0.0), timeout=2.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._publish_pose("reference", *reference)
            self._publish_pose("follower", *follower)
            if predicate():
                return True
            time.sleep(0.02)
        return predicate()

    def test_layout_starts_hold_moves_follower_and_completes(self):
        layout = {
            "reference": (0.0, 0.0, 0.0),
            "follower": (0.0, 0.8, 0.0),
        }
        with patch.multiple(
                "backend",
                _AUTO_CORRECTION_IDLE_S=1000.0,
                _AUTO_CORRECTION_INTERVAL_S=1000.0):
            startup = self.manager.start_manual_formation(
                self.ids, layout=layout)
            self._wait_for_subscriptions()
            self._publish_pose("reference")
            self._publish_pose("follower")
            self.assertEqual(startup.result(timeout=2), "manual")

            deadline = time.monotonic() + 2
            move = None
            while time.monotonic() < deadline:
                self._publish_pose("reference")
                self._publish_pose("follower")
                moves = [entry for entry in self._moves("follower")
                         if entry.get("y", 0.0) < -0.05]
                if moves:
                    move = moves[-1]
                    break
                time.sleep(0.02)
            self.assertIsNotNone(move)
            self.assertLess(move["y"], -0.05)
            self.assertEqual(self._moves("reference"), [])
            self.assertTrue(self._wireless("follower"))
            self.assertEqual(self._sport_moves("follower"), [])

            self.assertTrue(self._wait_until(
                lambda: (state := self.manager._manual_hold_state) is not None
                and state.get("formation_spec") is None
                and state.get("formation_result") == "aligned",
                follower=(0.0, -0.2, 0.0)))
            state = self.manager._manual_hold_state
            self.assertEqual(state["formation_result"], "aligned")
            self.assertEqual(self._wireless("follower")[-1],
                             {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0, "keys": 0})

    def test_layout_target_inside_minimum_clearance_is_rejected(self):
        layout = {
            "reference": (0.0, 0.0, 0.0),
            "follower": (0.0, 0.39, 0.0),
        }
        with patch.multiple(
                "backend",
                _AUTO_CORRECTION_IDLE_S=1000.0,
                _AUTO_CORRECTION_INTERVAL_S=1000.0):
            startup = self.manager.start_manual_formation(self.ids, layout=layout)
            self._wait_for_subscriptions()
            self._publish_pose("reference")
            self._publish_pose("follower")
            self.assertEqual(startup.result(timeout=2), "manual")
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                state = self.manager._manual_hold_state
                if state is not None and state.get("formation_result") == "rejected_too_close":
                    break
                self._publish_pose("reference")
                self._publish_pose("follower")
                time.sleep(0.02)
            state = self.manager._manual_hold_state
            self.assertEqual(state.get("formation_result"), "rejected_too_close")
            self.assertIsNone(state.get("formation_spec"))
            self.assertFalse(any(
                any(abs(value) > 1e-6 for value in move.values())
                for move in self._moves("follower")
            ))

    def _hold(self, *, mcp=False, follower=(0., 0., 0.)):
        startup = self.manager.start_manual_relative_position_hold(
            self.ids, "reference", mcp_control=mcp)
        self._wait_for_subscriptions()
        self._publish_pose("reference")
        self._publish_pose("follower", *follower)
        self.assertEqual(startup.result(timeout=2), "manual")
        return self.manager._manual_hold_state

    def _closing_row(self, left=.54, target=.40):
        self.manager.avoidance_state = lambda rid: AvoidanceState(True, True, "verified")
        start = (0., left - 1., 0.)
        state = self._hold(follower=start, mcp=True)
        layout = {"reference": (0., 0., 0.), "follower": (0., target, 0.)}
        self.manager.start_manual_formation(self.ids, layout=layout).result(1)
        self.assertTrue(self._wait_until(lambda: bool(self._moves("follower")), follower=start))
        return state

    def _assert_group_stopped(self, state):
        self.assertEqual(state["formation_result"], "failed")
        self.assertEqual(state["formation_error"], state["hold_error"])
        self.assertIsNone(state["formation_spec"])
        self.assertFalse(state["moving"])
        for rid in self.ids:
            self.assertEqual(self._moves(rid)[-1], {"x": 0., "y": 0., "z": 0.})

    def _local_pair(self, *, yaw=6., forward=0., left=-.774, mcp=False):
        # One verified-off read and one timeout, as in the desktop incident.
        self.readings = {"reference": AvoidanceState(False, False, "verified"),
                         "follower": AvoidanceState(False, None, "error", timed_out=True)}
        self.manager.avoidance_state = self.readings.__getitem__
        self.requests = []
        self.manager.local_adjustment_requested.connect(self.requests.append, Qt.ConnectionType.DirectConnection)
        self.initial = (forward, left - 1., math.radians(yaw))
        return self._hold(follower=self.initial, mcp=mcp)

    def _ask_local(self, left=None):
        layout = None if left is None else {"reference": (0., 0., 0.), "follower": (0., left, 0.)}
        self.manager.start_manual_formation(
            self.ids, layout=layout, straighten=layout is None, prompt_local=True).result(1)

    def test_near_local_already_aligned_reviews_without_stick_sport_or_avoidance_writes(self):
        state = self._local_pair(yaw=.8117, forward=.035288, left=-.774091)
        for target in (None, -.78):
            started = time.monotonic()
            self._ask_local(target)
            self.assertTrue(self._wait_until(lambda: state["formation_result"] == "aligned",
                                             follower=self.initial))
            self.assertGreaterEqual(time.monotonic() - started, .40)
            self.assertIs(self.manager._manual_hold_state, state)
            self.assertFalse(self.requests)
            for robot in self.robots.values():
                self.assertFalse(any(topic in (RTC_TOPIC["WIRELESS_CONTROLLER"], RTC_TOPIC["SPORT_MOD"],
                                               RTC_TOPIC["OBSTACLES_AVOID"])
                                     for topic, *_ in robot.conn.datachannel.pub_sub.published))

    def test_local_review_cannot_fall_through_to_motion_after_a_transient(self):
        state = self._local_pair(yaw=2., left=.78)
        self._ask_local()
        self.assertTrue(self._wait_until(lambda: "review_frames" in state, follower=self.initial))
        # A new out-of-band sample followed by an immediate rebound must stick.
        self._publish_pose("follower", 0., -.22, math.radians(4.))
        self._publish_pose("follower", *self.initial)
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None, follower=self.initial))
        self.assertEqual(state["formation_result"], "failed")
        self.assertFalse(self.requests)
        self.assertFalse(self._moves("follower"))

    def test_local_confirmation_is_for_one_motion_only_and_a_no_does_not_retry(self):
        state = self._local_pair()
        self._ask_local()
        self.assertTrue(self._wait_until(lambda: bool(self.requests), follower=self.initial))
        first = self.requests[0]
        self.assertTrue(first.straighten)
        self.assertAlmostEqual(first.turn_deg, 6.)
        self.assertFalse(self._wait_until(lambda: bool(self._moves("follower")), follower=self.initial, timeout=.15))
        first.decision.set_result(True)
        self.assertTrue(self._wait_until(lambda: state["moving"], follower=self.initial))
        turn = self._moves("follower")[-1]
        self.assertEqual((turn["x"], turn["y"]), (0., 0.))
        self.assertLess(turn["z"], 0.)
        self.assertLessEqual(abs(turn["z"]), math.radians(5.))
        pose = (*self.initial[:2], 0.)
        self.assertTrue(self._wait_until(lambda: state["formation_result"] == "aligned", follower=pose))
        sent = len(self._moves("follower"))
        self._ask_local(-.68)
        self.assertTrue(self._wait_until(lambda: len(self.requests) == 2, follower=pose))
        self.assertIsNot(first, self.requests[1])
        self.requests[1].decision.set_result(False)
        self.assertTrue(self._wait_until(lambda: state["formation_result"] == "cancelled", follower=pose))
        self.assertEqual(len(self._moves("follower")), sent)
        self.assertIsNone(state["formation_spec"])
        self.assertFalse(any(any(cmd.values()) for cmd in self._moves("reference")))

    def test_local_row_is_speed_limited_and_stops_on_changed_avoidance(self):
        state = self._local_pair(yaw=0., left=-.66)
        self._ask_local(-.78)
        self.assertTrue(self._wait_until(lambda: bool(self.requests), follower=self.initial))
        self.assertAlmostEqual(self.requests[0].distance_m, .12)
        self.requests[0].decision.set_result(True)
        self.assertTrue(self._wait_until(lambda: state["moving"], follower=self.initial))
        cmd = self._moves("follower")[-1]
        self.assertLess(cmd["y"], 0.)
        self.assertLessEqual(math.hypot(cmd["x"], cmd["y"]), .060001)
        self.readings["follower"] = AvoidanceState(True, None, "pending")
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None, follower=self.initial))
        self._assert_group_stopped(state)
        self.assertIn("避障", state["hold_error"])

    def test_local_confirmation_does_not_survive_a_stop(self):
        state = self._local_pair()
        self._ask_local()
        self.assertTrue(self._wait_until(lambda: bool(self.requests), follower=self.initial))
        self.manager.cancel_manual_formation(self.ids).result(1)
        self.assertTrue(self._wait_until(self.requests[0].decision.cancelled, follower=self.initial))
        self.assertEqual(state["formation_result"], "cancelled")
        self.assertFalse(self._moves("follower"))

    def test_local_confirmation_does_not_follow_displaced_robots(self):
        state = self._local_pair()
        self._ask_local()
        self.assertTrue(self._wait_until(lambda: bool(self.requests), follower=self.initial))
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                         follower=(.03, *self.initial[1:])))
        self.assertTrue(self.requests[0].decision.cancelled())
        self.assertIn("确认期间", state["hold_error"])
        self.assertFalse(self._moves("follower"))

    def test_local_confirmation_timeout_never_arms_motion(self):
        state = self._local_pair()
        with patch("backend._LOCAL_CONFIRMATION_S", .12):
            self._ask_local()
            self.assertTrue(self._wait_until(lambda: state["formation_result"] == "cancelled",
                                             follower=self.initial))
        self.assertTrue(self.requests[0].decision.cancelled())
        self.assertFalse(self._moves("follower"))

    def test_opening_to_80_cm_requires_movement_even_if_within_five_cm(self):
        state = self._local_pair(yaw=0.)
        self._ask_local(-.80)
        self.assertTrue(self._wait_until(lambda: bool(self.requests), follower=self.initial))
        self.requests[0].decision.set_result(False)
        self.assertTrue(self._wait_until(lambda: state["formation_result"] == "cancelled", follower=self.initial))
        self.assertFalse(self._moves("follower"))

    def test_long_local_row_waits_for_consent_and_limits_speed(self):
        state = self._local_pair(left=-.66)
        self._ask_local(-.95)
        self.assertTrue(self._wait_until(lambda: bool(self.requests), follower=self.initial))
        self.assertAlmostEqual(self.requests[0].distance_m, .29)
        self.assertFalse(self._moves("follower"))
        self.requests[0].decision.set_result(True)
        self.assertTrue(self._wait_until(lambda: state["moving"], follower=self.initial))
        move = self._moves("follower")[-1]
        self.assertLessEqual(math.hypot(move["x"], move["y"]), .060001)
        self.assertLess(move["y"], 0.)

    def test_unknown_sdk_readback_requires_an_explicit_decision_before_motion(self):
        state = self._local_pair()
        self.readings["follower"] = AvoidanceState(False, None, "error", detail="transport error")
        self._ask_local()
        self.assertTrue(self._wait_until(lambda: bool(self.requests), follower=self.initial))
        self.assertFalse(self._moves("follower"))
        self.requests[0].decision.set_result(False)
        self.assertTrue(self._wait_until(lambda: state["formation_result"] == "cancelled", follower=self.initial))
        self.assertFalse(self._moves("follower"))

    def test_wide_layout_unknown_avoidance_is_confirmed_and_speed_limited(self):
        state = self._local_pair(left=.95, forward=.08, yaw=0.)
        self.readings["reference"] = AvoidanceState(status="unsupported")
        self.readings["follower"] = AvoidanceState(status="error", detail="no read-back")
        self._ask_local(.95)
        self.assertTrue(self._wait_until(lambda: bool(self.requests), follower=self.initial))
        self.assertFalse(self.requests[0].compact)
        self.assertFalse(self._moves("follower"))
        self.requests[0].decision.set_result(True)
        self.assertTrue(self._wait_until(lambda: state["moving"], follower=self.initial))
        self.assertTrue(self._wait_until(lambda: state["formation_result"] == "aligned",
                                         follower=(.03, -.05, 0.)))
        self.assertTrue(all(math.hypot(m["x"], m["y"]) <= .060001 for m in self._moves("follower")))

    def test_wide_verified_turn_does_not_continue_after_avoidance_loss(self):
        state = self._local_pair(left=1., yaw=7.)
        self.readings.update(dict.fromkeys(self.ids, AvoidanceState(True, True, "verified")))
        self.manager.start_manual_formation(self.ids, straighten=True).result(1)
        self.assertTrue(self._wait_until(lambda: state["moving"], follower=self.initial))
        self.readings["follower"] = AvoidanceState(True, False, "mismatch")
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None, follower=self.initial))
        self._assert_group_stopped(state)
        self.assertFalse(self.requests)

    def test_close_request_cannot_be_promoted_to_ordinary_speed_by_pose_noise(self):
        state = self._local_pair(left=.799)
        self._ask_local()
        shifted = (0., -.199, self.initial[2])
        self.assertTrue(self._wait_until(lambda: bool(self.requests), follower=shifted))
        self.assertFalse(self._moves("follower"))
        self.requests[0].decision.set_result(True)
        self.assertTrue(self._wait_until(lambda: state["moving"], follower=shifted))
        self.assertLessEqual(abs(self._moves("follower")[-1]["z"]), math.radians(5.))

    def test_stationary_after_confirmation_does_not_use_pre_dialog_turn_threshold(self):
        state = self._local_pair(yaw=3.5)
        self._ask_local()
        self.assertTrue(self._wait_until(lambda: bool(self.requests), follower=self.initial))
        self.requests[0].decision.set_result(True)
        self.assertTrue(self._wait_until(lambda: state["formation_result"] == "aligned",
                                         follower=(*self.initial[:2], math.radians(2.6))))
        self.assertFalse(self._moves("follower"))

    def _confirm_widen_to_eighty(self):
        state = self._local_pair(yaw=0.)
        self._ask_local(-.80)
        self.assertTrue(self._wait_until(lambda: bool(self.requests), follower=self.initial))
        self.requests[0].decision.set_result(True)
        self.assertTrue(self._wait_until(lambda: state["moving"], follower=self.initial))
        self.assertTrue(self._wait_until(lambda: not state["moving"], follower=(0., -1.801, 0.)))
        return state

    def test_local_stop_review_must_not_hide_a_crossing_below_eighty_cm(self):
        state = self._confirm_widen_to_eighty()
        self._publish_pose("follower", 0., -1.799, 0.)
        self._publish_pose("follower", 0., -1.801, 0.)
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                         follower=(0., -1.801, 0.)))
        self._assert_group_stopped(state)

    def test_local_hold_driving_after_widening_does_not_need_a_second_decision(self):
        state = self._confirm_widen_to_eighty()
        pose = (0., -1.801, 0.)
        self.assertTrue(self._wait_until(lambda: state["formation_result"] == "aligned", follower=pose))
        self.manager.update_manual_relative_position_input(self.ids, 0., .6, 0.).result(1)
        self.assertTrue(self._wait_until(lambda: state["moving"], follower=pose, timeout=.6))
        self.assertTrue(all(self._moves(rid)[-1]["x"] > 0 for rid in self.ids))
        self.manager.update_manual_relative_position_input(self.ids, 0., 0., 0.).result(1)
        self.assertIs(self.manager._manual_hold_state, state)
        self.assertEqual(len(self.requests), 1)

    def test_close_manual_drive_with_avoidance_off_and_unknown_stays_in_hold(self):
        state = self._local_pair(yaw=0.)
        with patch.object(self.manager, "set_avoidance") as switch:
            for direction in (1., -1.):
                self.manager.update_manual_relative_position_input(self.ids, 0., direction, 0.).result(1)
                self.assertTrue(self._wait_until(
                    lambda: state["moving"], follower=self.initial, timeout=.6))
                for rid in self.ids:
                    self.assertAlmostEqual(self._moves(rid)[-1]["x"], direction * .06)
                self.manager.update_manual_relative_position_input(self.ids, 0., 0., 0.).result(1)
                self.assertIs(self.manager._manual_hold_state, state)
                for rid in self.ids:
                    self.assertFalse(any(self._moves(rid)[-1].values()))
            switch.assert_not_called()
        self.assertFalse(self.requests)
        # A manual drive must not grant a later automatic adjustment.
        self._ask_local(-.65)
        self.assertTrue(self._wait_until(lambda: bool(self.requests), follower=self.initial))
        self.requests[0].decision.set_result(False)
        self.assertTrue(self._wait_until(lambda: state["formation_result"] == "cancelled", follower=self.initial))

    def test_close_manual_drive_keeps_clearance_checks_through_avoidance_changes(self):
        state = self._local_pair(yaw=0., left=.5)
        self.readings.update(dict.fromkeys(self.ids, AvoidanceState(True, True, "verified")))
        self.manager.update_manual_relative_position_input(self.ids, 0., .6, 0.).result(1)
        self.assertTrue(self._wait_until(lambda: state["moving"], follower=self.initial))
        for reading in (AvoidanceState(False, None, "pending"), AvoidanceState(False, False, "verified")):
            self.readings["follower"] = reading
            count = state["drive_packets"]["follower"]
            self.manager.update_manual_relative_position_input(self.ids, 0., .6, 0.).result(1)
            self.assertTrue(self._wait_until(lambda n=count: state["drive_packets"]["follower"] > n,
                                             follower=self.initial, timeout=.6))
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                         follower=(0., -.53, 0.)))
        self.assertIn("间距过近", state["hold_error"])
        for rid in self.ids:
            self.assertFalse(any(self._moves(rid)[-1].values()))

    def test_close_manual_drive_without_avoidance_cannot_auto_recover(self):
        state = self._local_pair(yaw=0.)
        self.robots["follower"].needs_recovery = True
        self.manager.update_manual_relative_position_input(self.ids, 0., .6, 0.).result(1)
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                         follower=self.initial))
        self.assertIn("站立", state["hold_error"])
        for robot in self.robots.values():
            self.assertFalse(any(topic in (RTC_TOPIC["WIRELESS_CONTROLLER"], RTC_TOPIC["SPORT_MOD"])
                                 for topic, *_ in robot.conn.datachannel.pub_sub.published))

    def test_close_mcp_drive_still_requires_verified_avoidance(self):
        state = self._local_pair(yaw=0., mcp=True)
        self.manager.update_manual_relative_position_input(self.ids, 0., .6, 0.).result(1)
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                         follower=self.initial))
        self.assertIn("MCP", state["hold_error"])
        self.assertFalse(self.requests)
        self.assertFalse(any(self._moves(rid) for rid in self.ids))

    def test_recovery_is_never_sent_by_stationary_review(self):
        state = self._local_pair(yaw=1.)
        self.robots["follower"].needs_recovery = True
        with self.assertRaisesRegex(RuntimeError, "站立"):
            self._ask_local()
        self.assertIsNone(state["formation_spec"])
        self.assertFalse(self.requests)
        self.assertFalse(self._moves("follower"))
        self.assertFalse(any(topic == RTC_TOPIC["SPORT_MOD"] for topic, *_ in
                             self.robots["follower"].conn.datachannel.pub_sub.published))

    def test_mcp_cannot_request_a_desktop_exception_even_within_tolerance(self):
        self._local_pair(yaw=0., mcp=True)
        with self.assertRaisesRegex(RuntimeError, "MCP"):
            self._ask_local()
        self.assertFalse(self.requests)
        self.assertFalse(self._moves("follower"))

    def _column_request(self, *, mcp=False):
        self.manager.avoidance_state = lambda rid: AvoidanceState(True, True, "verified")
        state = self._hold(mcp=mcp, follower=(0., -.33, 0.))
        return state, dict(layout={"reference": (0., 0., 0.), "follower": (.80, 0., 0.)},
                           column_start=FormationSlot(0., .67, 0.))

    def _ask_column(self):
        state = self._local_pair(yaw=0., left=.67)
        self.manager.start_manual_formation(
            self.ids, layout={"reference": (0., 0., 0.), "follower": (.80, 0., 0.)},
            column_start=FormationSlot(0., .67, 0.), prompt_local=True).result(1)
        self.assertTrue(self._wait_until(lambda: bool(self.requests), follower=self.initial))
        request, = self.requests
        self.assertAlmostEqual(request.column_plan.opening.left_m, .90)
        self.assertEqual(request.target, FormationSlot(.80, 0., 0.))
        self.assertEqual(request.column_plan.path[-1], request.target)
        self.assertFalse(any(self._moves(rid) for rid in self.ids))
        return state, request.decision

    def _column_brake(self, *, unverified=False):
        if unverified:
            state, decision = self._ask_column()
            decision.set_result(True)
        else:
            state, request = self._column_request()
            self.manager.start_manual_formation(self.ids, **request).result(1)
        self.assertTrue(self._wait_until(lambda: state["moving"], follower=(0., -.33, 0.)))
        self.assertTrue(self._wait_until(lambda: not state["moving"], follower=(0., -.12, 0.)))
        moves = self._moves("follower")
        self.assertTrue(any(cmd["y"] for cmd in moves))
        self.assertTrue(all(cmd["x"] == cmd["z"] == 0. and 0. <= cmd["y"] <= .060001 for cmd in moves))
        self.assertFalse(any(moves[-1].values()))
        self.assertIsNone(state["formation_result"])
        return state

    def test_column_reviews_both_stops_and_uses_one_request_through_the_arc(self):
        self._finish_column(self._column_brake())

    def test_unverified_column_requires_one_confirmation_for_both_legs(self):
        self._finish_column(self._column_brake(unverified=True))
        self.assertEqual(len(self.requests), 1)

    def test_rejecting_column_stays_stationary_and_keeps_hold(self):
        state, decision = self._ask_column()
        decision.set_result(False)
        self.assertTrue(self._wait_until(lambda: state["formation_result"] == "cancelled", follower=self.initial))
        self.assertIs(self.manager._manual_hold_state, state)
        self.assertFalse(any(self._moves(rid) for rid in self.ids))

    def test_column_confirmation_cannot_survive_readback_change_at_handoff(self):
        state = self._column_brake(unverified=True)
        self.readings["follower"] = AvoidanceState(True, None, "pending")
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None, follower=(0., -.12, 0.)))
        self._assert_group_stopped(state)
        self.assertIn("避障", state["hold_error"])
        self.assertFalse(any(cmd["x"] for cmd in self._moves("follower")))

    def _finish_column(self, state):
        spec, revision = state["formation_spec"], state["formation_revision"]
        plan = plan_column_transition(spec["column_start"], FormationSlot(.80, 0., 0.))
        resume = time.monotonic()
        self.assertTrue(self._wait_until(lambda: state["moving"], follower=(0., -.12, 0.)))
        self.assertGreaterEqual(time.monotonic() - resume, .38)
        self.assertGreater(self._moves("follower")[-1]["x"], 0.)
        for slot in plan.path[2:-1]:
            self.assertIs(state["formation_spec"], spec)
            self.assertEqual(state["formation_revision"], revision)
            self.assertIsNone(state["formation_result"])
            count = len(self._moves("follower"))
            self.assertTrue(self._wait_until(lambda n=count: len(self._moves("follower")) >= n + 2,
                                             follower=(slot.forward_m, slot.left_m - 1., 0.)))
        final = (.83, -1., 0.)
        self.assertTrue(self._wait_until(lambda: not state["moving"], follower=final))
        self.assertIsNone(state["formation_result"])
        brake = time.monotonic()
        self.assertTrue(self._wait_until(lambda: state["formation_result"] == "aligned", follower=final))
        self.assertGreaterEqual(time.monotonic() - brake, .38)
        self.assertIsNone(state["formation_spec"])
        self.assertFalse(any(any(cmd.values()) for cmd in self._moves("reference")))
        self.assertFalse(any(self._moves("follower")[-1].values()))
        self.assertTrue(all(math.hypot(cmd["x"], cmd["y"]) <= .120001 for cmd in self._moves("follower")))

    def test_cancel_at_opening_stop_cannot_launch_column_arc(self):
        state = self._column_brake()
        self.manager.cancel_manual_formation(self.ids).result(1)
        self.assertFalse(self._wait_until(lambda: state["moving"], follower=(0., -.12, 0.), timeout=.65))
        self.assertEqual(state["formation_result"], "cancelled")
        self.assertFalse(any(cmd["x"] for cmd in self._moves("follower")))

    def test_column_drift_after_opening_stop_does_not_begin_arc(self):
        state = self._column_brake()
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                         follower=(0., -.105, 0.)))
        self._assert_group_stopped(state)
        self.assertIn("停车后", state["hold_error"])
        self.assertFalse(any(cmd["x"] for cmd in self._moves("follower")))

    def _transient_column_pose(self, follower):
        # Queue both accepted samples on the same loop turn, before the
        # controller can poll the latest pose again.
        async def burst():
            self._publish_pose("reference")
            self._publish_pose("follower", *follower)
            self._publish_pose("follower", 0., -.12, 0.)
            await asyncio.sleep(0)
        self.manager._submit(burst()).result(1)

    def test_column_catches_rebound_between_two_stop_review_ticks(self):
        state = self._column_brake()
        self._transient_column_pose((0., -.105, 0.))
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                         follower=(0., -.12, 0.), timeout=.75))
        self._assert_group_stopped(state)
        self.assertIn("停车后", state["hold_error"])
        self.assertFalse(any(cmd["x"] for cmd in self._moves("follower")))

    def test_column_catches_clearance_loss_between_orbit_ticks(self):
        state = self._column_brake()
        self.assertTrue(self._wait_until(lambda: state["moving"], follower=(0., -.12, 0.)))
        self._transient_column_pose((0., -.21, 0.))
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                         follower=(0., -.12, 0.), timeout=.75))
        self._assert_group_stopped(state)
        self.assertIn("80 cm", state["hold_error"])

    def test_column_keeps_both_avoidance_checks_after_leaving_close_range(self):
        state = self._column_brake()
        self.assertTrue(self._wait_until(lambda: state["moving"], follower=(0., -.12, 0.)))
        self.manager.avoidance_state = lambda rid: AvoidanceState(True, rid != "reference", "verified")
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                         follower=(0., -.12, 0.)))
        self._assert_group_stopped(state)
        self.assertIn("避障", state["hold_error"])
        self.assertNotIn("MCP", state["hold_error"])

    def test_column_disallows_avoidance_override_or_unverified_start(self):
        state, request = self._column_request()
        with self.assertRaises(ValueError):
            self.manager.start_manual_formation(self.ids, disable_avoidance=True, **request)
        self.manager.avoidance_state = lambda rid: AvoidanceState(False, False, "verified")
        with self.assertRaisesRegex(RuntimeError, "reference.*避障已关闭"):
            self.manager.start_manual_formation(self.ids, **request).result(1)
        self.assertIsNone(state["formation_spec"])
        self.assertFalse(self._moves("follower"))

    def test_column_cannot_be_requested_from_an_mcp_hold(self):
        state, request = self._column_request(mcp=True)
        with self.assertRaises(ValueError):
            self.manager.start_manual_formation(self.ids, **request)
        self.assertIsNone(state["formation_spec"])
        self.assertFalse(self._moves("follower"))

    def test_column_does_not_start_from_a_stale_preview(self):
        state, request = self._column_request()
        request["column_start"] = FormationSlot(0., .58, 0.)
        self.manager.start_manual_formation(self.ids, **request).result(1)
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                         follower=(0., -.33, 0.)))
        self.assertIn("预览", state["hold_error"])
        self.assertFalse(self._moves("follower"))

    def test_column_waits_for_the_solver_even_after_manual_input_cancels_its_task(self):
        started, release = threading.Event(), threading.Event()
        self.manager.avoidance_state = lambda rid: AvoidanceState(True, True, "verified")

        async def attach(rid, callback):
            callback(np.array([[0., 0., .1]]),
                     SimpleNamespace(frame_id="odom", robot_center=(0., 0., .3)))

        def solve(**kwargs):
            started.set()
            release.wait(4)
            return SimpleNamespace(provisional=True, poses=())

        # Cross the compact boundary during the idle fit. The manual input
        # may interrupt it, but a new automatic layout must wait for the CPU.
        far, near = (0., -.199, 0.), (0., -.201, 0.)
        with (patch.multiple("backend", _AUTO_CORRECTION_IDLE_S=0., _AUTO_CORRECTION_INTERVAL_S=300.,
                             _AUTO_CORRECTION_MIN_FRAMES=1, _AUTO_CORRECTION_MIN_POINTS=1),
              patch.object(self.manager, "_attach_lidar_preview", side_effect=attach),
              patch.object(self.manager, "_detach_lidar_preview", new=AsyncMock()),
              patch("lidar_mapping.estimate_planar_preview", side_effect=solve)):
            try:
                state = self._hold(follower=far)
                self.assertTrue(self._wait_until(started.is_set, follower=far))
                task = state["auto_correction_task"]
                self.manager.update_manual_relative_position_input(self.ids, 0., .02, 0.).result(1)
                self.assertTrue(self._wait_until(lambda: state["moving"], follower=far))
                self.manager.update_manual_relative_position_input(self.ids, 0., 0., 0.).result(1)
                self.assertTrue(self._wait_until(task.cancelled, follower=near))
                count = len(self._moves("follower"))
                self.manager.start_manual_formation(
                    self.ids, layout={"reference": (0., 0., 0.), "follower": (.80, 0., 0.)},
                    column_start=FormationSlot(0., .799, 0.)).result(1)
                self.assertFalse(self._wait_until(lambda: len(self._moves("follower")) > count,
                                                  follower=near, timeout=.20))
            finally:
                release.set()
            self.assertTrue(self._wait_until(lambda: state["moving"], follower=near))
            self.assertGreater(self._moves("follower")[-1]["y"], 0.)

    def test_close_row_never_switches_to_an_unpreviewed_column_automatically(self):
        state, request = self._column_request()
        self.manager.start_manual_formation(self.ids, layout=request["layout"]).result(1)
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                         follower=(0., -.33, 0.)))
        self.assertEqual(state["formation_result"], "failed")
        self.assertFalse(self._moves("follower"))

    def test_close_row_with_asymmetric_feedback_settles_after_both_update(self):
        self.manager.avoidance_state = lambda rid: AvoidanceState(True, True, "verified")
        x, y, yaw = -.025, -.48, math.radians(3.5)
        state = self._hold(follower=(x, y, yaw), mcp=True)
        layout = {"reference": (0., 0., 0.), "follower": (0., .40, 0.)}
        self.manager.start_manual_formation(self.ids, layout=layout).result(1)
        start = previous = time.monotonic()
        next_reference = start
        first_zero = None
        while time.monotonic() - start < 4 and state["formation_spec"] is not None:
            now = time.monotonic()
            dt, previous = min(.05, now - previous), now
            moves = self._moves("follower")
            if moves:
                cmd = moves[-1]
                self.assertLessEqual(math.hypot(cmd["x"], cmd["y"]), .0600001)
                self.assertLessEqual(abs(cmd["z"]), math.radians(5.00001))
                if not any(cmd.values()):
                    first_zero = first_zero or now
                self.assertTrue(first_zero is None or not any(cmd.values()))
                x += dt * (cmd["x"] * math.cos(yaw) - cmd["y"] * math.sin(yaw))
                y += dt * (cmd["x"] * math.sin(yaw) + cmd["y"] * math.cos(yaw))
                yaw += dt * cmd["z"]
            if now >= next_reference:
                self._publish_pose("reference")
                next_reference = now + .07
            self._publish_pose("follower", x, y, yaw)
            time.sleep(.01)
        self.assertEqual(state["formation_result"], "aligned")
        self.assertIsNotNone(first_zero)
        self.assertEqual(state["drive_packets"], dict.fromkeys(self.ids, 0))
        self.assertEqual(state["formation_packets"], {
            "reference": 0, "follower": sum(any(cmd.values()) for cmd in self._moves("follower"))})
        self.assertGreaterEqual(time.monotonic() - first_zero, .39)
        self.assertGreaterEqual(1 + y, .42)
        self.assertLessEqual(math.hypot(x, 1 + y - .40), .05)
        self.assertLessEqual(abs(yaw), math.radians(3.))

    def test_close_row_single_good_frame_then_drift_cannot_report_arrival_or_restart(self):
        state = self._closing_row()
        self.assertTrue(self._wait_until(lambda: not state["moving"], follower=(0., -.554, 0.)))
        count = len(self._moves("follower"))
        self.assertIsNone(state["formation_result"])
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                         follower=(0., -.46, 0.)))
        self._assert_group_stopped(state)
        self.assertEqual(len(self._moves("follower")), count)

    def test_outward_step_stops_on_fore_aft_drift_without_commanding_a_reverse(self):
        state = self._closing_row(left=.65, target=.71)
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                         follower=(.022, -.338, 0.)))
        self._assert_group_stopped(state)
        self.assertIn("外移", state["hold_error"])
        self.assertTrue(all(move["x"] == move["z"] == 0 and move["y"] >= 0
                            for move in self._moves("follower")))

    def test_desktop_close_row_does_not_brake_on_a_single_three_degree_crossing(self):
        self.manager.avoidance_state = lambda rid: AvoidanceState(True, True, "verified")
        def sample(deg):
            return -.015, -.341, math.radians(deg)

        state = self._hold(follower=sample(3.4))
        self.manager.start_manual_formation(
            self.ids, layout={"reference": (0., 0., 0.), "follower": (0., .66, 0.)}).result(1)
        self.assertTrue(self._wait_until(lambda: bool(self._moves("follower")), follower=sample(3.4)))
        count = len(self._moves("follower"))
        self.assertTrue(self._wait_until(lambda: len(self._moves("follower")) > count, follower=sample(2.9)))
        self.assertTrue(state["moving"])
        self.assertTrue(self._wait_until(lambda: not state["moving"], follower=sample(1.9)))
        stopped = time.monotonic()
        count = len(self._moves("follower"))
        self.assertTrue(self._wait_until(lambda: state["formation_result"] == "aligned", follower=sample(2.6)))
        self.assertGreaterEqual(time.monotonic() - stopped, .38)
        self.assertEqual(len(self._moves("follower")), count)
        self.assertFalse(any(m["x"] or m["y"] for m in self._moves("follower")))

    def test_desktop_straighten_logs_the_specific_post_stop_deviation(self):
        self.manager.avoidance_state = lambda rid: AvoidanceState(True, True, "verified")
        start = (-.02, -.342, math.radians(3.2))
        state = self._hold(follower=start)
        self.manager.start_manual_formation(self.ids, straighten=True).result(1)
        self.assertTrue(self._wait_until(lambda: bool(self._moves("follower")), follower=start))
        self.assertTrue(self._wait_until(lambda: not state["moving"], follower=(*start[:2], math.radians(1.9))))
        count = len(self._moves("follower"))
        with self.assertLogs("unitree.backend", level="WARNING") as log:
            self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None, follower=start))
        self.assertIn("yaw_drift_deg=1.30", " ".join(log.output))
        self.assertEqual(len(self._moves("follower")), count)
        self._assert_group_stopped(state)

    @patch.object(RobotManager, "avoidance_state", lambda self, rid: AvoidanceState(True, True, "verified"))
    def test_desktop_short_translation_does_not_count_turning_in_place_as_progress(self):
        # Replay the right-side 70 cm target: the body starts 6 cm ahead,
        # yaw improves from 4.7 to about one degree but translation stalls.
        start = (.060, -1.697, math.radians(4.7))
        state = self._hold(follower=start)
        layout = {"reference": (0., 0., 0.), "follower": (0., -.70, 0.)}
        self.manager.start_manual_formation(self.ids, layout=layout).result(1)
        self.assertTrue(self._wait_until(lambda: bool(self._moves("follower")), follower=start))
        first = time.monotonic()
        while time.monotonic() - first < .90:
            self._publish_pose("reference")
            self._publish_pose("follower", .060, -1.697, math.radians(4.7))
            time.sleep(.02)
        self.assertTrue(self._wait_until(lambda: state["formation_result"] == "stalled",
                                         follower=(.059, -1.697, math.radians(1.1)), timeout=1.))
        self.assertLess(time.monotonic() - first, 2.)
        self.assertTrue(all(cmd["z"] == 0. for cmd in self._moves("follower")[-5:]))
        self.assertEqual(self._moves("follower")[-1], {"x": 0., "y": 0., "z": 0.})

    def test_close_row_one_frozen_peer_cannot_confirm_settling(self):
        state = self._closing_row()
        deadline = time.monotonic() + 1.
        while self.manager._manual_hold_state and time.monotonic() < deadline:
            self._publish_pose("follower", 0., -.554)
            time.sleep(.01)
        self.assertIsNone(self.manager._manual_hold_state)
        self._assert_group_stopped(state)

    def test_fine_adjustment_leaves_room_for_millimetre_noise_after_braking(self):
        state = self._closing_row(left=.59, target=.66)
        count = len(self._moves("follower"))
        # At 18 mm from goal, keep approaching. Brake inside 15 mm.
        self.assertTrue(self._wait_until(lambda: len(self._moves("follower")) > count,
                                         follower=(0., -.358, math.radians(1.2))))
        self.assertTrue(state["moving"])
        self.assertTrue(self._wait_until(lambda: not state["moving"],
                                         follower=(0., -.354, math.radians(.9))))
        count = len(self._moves("follower"))
        # A 2 mm, 0.3 degree change remains inside the final tolerances.
        self.assertTrue(self._wait_until(lambda: state["formation_result"] == "aligned",
                                         follower=(0., -.356, math.radians(1.2))))
        self.assertEqual(len(self._moves("follower")), count)

    def test_arrival_tolerance_cannot_consume_the_close_row_reserve(self):
        state = self._closing_row()
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                         follower=(0., -.59, 0.)))
        self._assert_group_stopped(state)

    def test_ordinary_alignment_stops_if_an_update_enters_the_compact_corridor(self):
        state = self._closing_row(left=.90, target=.80)
        before = len(self._moves("follower"))
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                         follower=(0., -.218, 0.)))
        self._assert_group_stopped(state)
        self.assertFalse(any(any(cmd.values()) for cmd in self._moves("follower")[before:]))

    def test_cancel_pending_layout_during_handshake_does_not_arm_it_later(self):
        self.manager.avoidance_state = lambda rid: AvoidanceState(True, True, "verified")
        layout = {"reference": (0., 0., 0.), "follower": (0., .40, 0.)}
        startup = self.manager.start_manual_formation(self.ids, layout=layout)
        self._wait_for_subscriptions()
        self.manager.cancel_manual_formation(self.ids).result(1)
        self._publish_pose("reference")
        self._publish_pose("follower", 0., -.46)
        self.assertEqual(startup.result(1), "manual")
        state = self.manager._manual_hold_state
        self.assertTrue(self._wait_until(lambda: state["formation_result"] == "cancelled",
                                         follower=(0., -.46, 0.)))
        self.assertFalse(self._wireless("follower"))

    def test_cancel_active_layout_neutralizes_before_completion_and_does_not_replay(self):
        state = self._closing_row()
        self.manager.cancel_manual_formation().result(1)
        self.assertEqual(state["formation_result"], "cancelled")
        for rid in self.ids:
            self.assertEqual(self._moves(rid)[-1], {"x": 0., "y": 0., "z": 0.})
        count = len(self._moves("follower"))
        self._wait_until(lambda: False, follower=(0., -.46, 0.), timeout=.15)
        self.assertEqual(len(self._moves("follower")), count)

    def test_stalled_row_stops_without_reporting_success(self):
        with patch("backend._FORMATION_ALIGN_STALL_S", .15):
            state = self._closing_row()
            self.assertTrue(self._wait_until(lambda: state["formation_result"] == "stalled",
                                             follower=(0., -.46, 0.)))
        self.assertFalse(state["moving"])
        self.assertEqual(self._moves("follower")[-1], {"x": 0., "y": 0., "z": 0.})

    def _remote_stall(self, *, straighten=False):
        self.manager.avoidance_state = lambda rid: AvoidanceState(True, True, "verified")
        initial = (0., -.36, math.radians(5.1) if straighten else 0.)
        plateau = (0., -.36, math.radians(2.4)) if straighten else (0., -.344, 0.)
        with patch("backend._MCP_ALIGN_STALL_S", .15):
            state = self._hold(follower=initial, mcp=True)
            layout = None if straighten else {"reference": (0., 0., 0.), "follower": (0., .708, 0.)}
            self.manager.start_manual_formation(self.ids, layout=layout, straighten=straighten).result(1)
            self.assertTrue(self._wait_until(lambda: state["moving"], follower=initial))
            self.assertTrue(self._wait_until(lambda: state["formation_result"] == "stalled",
                                             follower=plateau))
        self.assertFalse(state["moving"])
        self.assertIsNotNone(state["formation_spec"])
        for rid in self.ids:
            self.assertEqual(self._moves(rid)[-1], {"x": 0., "y": 0., "z": 0.})
        return state, plateau

    def test_stalled_heading_uses_post_rebound_pose_for_next_hold(self):
        from relative_position import formation_target_pose
        with patch("relative_position.formation_target_pose", wraps=formation_target_pose) as target:
            state, plateau = self._remote_stall(straighten=True)
            count = len(self._moves("follower"))
            def finished():
                return state["formation_spec"] is None
            self.assertFalse(self._wait_until(finished, follower=plateau, timeout=.40))
            rebound = (0., -.36, math.radians(3.7))
            self.assertFalse(self._wait_until(finished, follower=rebound, timeout=.30))
            self.assertTrue(self._wait_until(finished, follower=rebound))
            self.assertEqual(state["formation_result"], "stalled")
            self.assertEqual(len(self._moves("follower")), count)
            self.assertNotIn("formation_rebase_pending", state)
            # Only a fresh simulated manual input may use the new baseline.
            self.manager.update_manual_relative_position_input(self.ids, 0., .05, 0.).result(1)
            self.assertTrue(self._wait_until(lambda: state["drive_packets"]["follower"], follower=rebound))
            self.assertAlmostEqual(target.call_args.args[2][3], rebound[2])

    def test_stalled_side_step_restarts_quiet_window_on_late_five_mm_rebound(self):
        state, plateau = self._remote_stall()
        counts = [len(self._moves(rid)) for rid in self.ids]
        def finished():
            return state["formation_spec"] is None
        self.assertFalse(self._wait_until(finished, follower=plateau, timeout=.55))
        rebound = (0., -.349, 0.)
        self.assertFalse(self._wait_until(finished, follower=rebound, timeout=.25))
        self.assertTrue(self._wait_until(finished, follower=rebound))
        self.assertEqual(state["formation_result"], "stalled")
        self.assertEqual([len(self._moves(rid)) for rid in self.ids], counts)

    def test_stalled_row_losing_feedback_exits_without_rebasing(self):
        state, _ = self._remote_stall()
        count = len(self._moves("follower"))
        until = time.monotonic() + 1.
        while self.manager._manual_hold_state is not None and time.monotonic() < until:
            self._publish_pose("reference")
            time.sleep(.02)
        self.assertIsNone(self.manager._manual_hold_state)
        self.assertTrue(state["hold_error"])
        self.assertEqual(state["formation_result"], "stalled")
        self.assertNotIn("formation_rebase_pending", state)
        self.assertEqual(len(self._moves("follower")), count)

    def test_stalled_row_cannot_count_an_unobserved_gap_as_quiet_time(self):
        state, plateau = self._remote_stall()
        count = len(self._moves("follower"))
        self._wait_until(lambda: False, follower=plateau, timeout=.10)

        def catch_up():
            # The first observation after a delayed tick looks fresh but the
            # intervening trajectory was not visible to the controller.
            time.sleep(.34)
            state["pose_times"].update(dict.fromkeys(self.ids, self.manager._loop.time()))

        self.manager._loop.call_soon_threadsafe(catch_up)
        time.sleep(.36)
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                         follower=plateau, timeout=1.))
        self.assertEqual(state["formation_result"], "stalled")
        self.assertIn("位姿过期", state["hold_error"])
        self.assertEqual(len(self._moves("follower")), count)

    def test_stalled_row_cancellation_does_not_wait_for_the_feedback_window(self):
        state, _ = self._remote_stall()
        count = len(self._moves("follower"))
        self.manager.cancel_relative_position_hold("manual").result(timeout=.35)
        self.assertIsNone(self.manager._manual_hold_state)
        self.assertIsNone(state["formation_spec"])
        self.assertEqual(state["formation_result"], "stalled")
        self.assertEqual(len(self._moves("follower")), count)

    def test_stalled_row_that_never_settles_releases_hold_on_review_timeout(self):
        state, _ = self._remote_stall()
        count = len(self._moves("follower"))
        started = time.monotonic()
        while self.manager._manual_hold_state is not None and time.monotonic() - started < 2.6:
            self._publish_pose("reference")
            shift = .008 if int((time.monotonic() - started) * 8) % 2 else 0.
            self._publish_pose("follower", y=-.344 - shift)
            time.sleep(.02)
        self.assertIsNone(self.manager._manual_hold_state)
        self.assertIn("未稳定", state["hold_error"])
        self.assertEqual(state["formation_result"], "stalled")
        self.assertEqual(len(self._moves("follower")), count)

    def test_remote_in_tolerance_frame_must_remain_good_for_400_ms(self):
        state = self._closing_row()
        self.assertTrue(self._wait_until(lambda: not state["moving"], follower=(0., -.554, 0.)))
        count = len(self._moves("follower"))
        self.assertFalse(self._wait_until(lambda: state["formation_spec"] is None,
                                          follower=(0., -.554, 0.), timeout=.30))
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                         follower=(0., -.54, 0.)))
        self._assert_group_stopped(state)
        self.assertEqual(len(self._moves("follower")), count)

    def test_remote_motion_deadline_does_not_cut_short_post_stop_review(self):
        # Simulate slow but steady progress until just before the 5 s limit.
        state = self._closing_row()
        start = time.monotonic()
        while time.monotonic() - start < 4.70:
            self._publish_pose("reference")
            self._publish_pose("follower", y=-.46 - .015 * (time.monotonic() - start))
            time.sleep(.02)
        self.assertTrue(self._wait_until(lambda: not state["moving"], follower=(0., -.554, 0.)))
        count = len(self._moves("follower"))
        self.assertTrue(self._wait_until(lambda: state["formation_spec"] is None,
                                         follower=(0., -.554, 0.)))
        self.assertGreater(time.monotonic() - start, 5.)
        self.assertEqual(state["formation_result"], "aligned")
        self.assertEqual(len(self._moves("follower")), count)

    def test_remote_timeout_never_turns_into_arrival_during_post_stop_review(self):
        state = self._closing_row()
        start = time.monotonic()
        while state["moving"] and time.monotonic() - start < 5.7:
            self._publish_pose("reference")
            self._publish_pose("follower", y=-.46 - .018 * (time.monotonic() - start))
            time.sleep(.02)
        self.assertEqual(state["formation_result"], "timeout")
        self.assertIsNotNone(state["formation_spec"])
        count = len(self._moves("follower"))
        self.assertTrue(self._wait_until(lambda: state["formation_spec"] is None,
                                         follower=(0., -.554, 0.)))
        self.assertEqual(state["formation_result"], "timeout")
        self.assertEqual(len(self._moves("follower")), count)

    def test_stall_without_successful_brake_submission_never_rebases(self):
        with patch("backend._MCP_ALIGN_STALL_S", .15):
            state = self._closing_row()
            pub = state["pubs"]["follower"]
            submit = pub.publish_without_callback

            def reject_brake(topic, payload, *args):
                if topic == RTC_TOPIC["SPORT_MOD"] and payload["header"]["identity"]["api_id"] == SPORT_CMD["StopMove"]:
                    return False
                return submit(topic, payload, *args)

            with patch.object(pub, "publish_without_callback", side_effect=reject_brake):
                self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                                 follower=(0., -.46, 0.)))
        self.assertTrue(state["stop_failed"])
        self.assertEqual(state["formation_result"], "stalled")
        self.assertEqual(state["hold_error"], state["formation_error"])
        self.assertNotIn("formation_rebase_pending", state)

    def test_compact_layout_does_not_swap_sides(self):
        self.manager.avoidance_state = lambda rid: AvoidanceState(True, True, "verified")
        state = self._hold(follower=(0., -.46, 0.))
        layout = {"reference": (0., 0., 0.), "follower": (0., -.50, 0.)}
        self.manager.start_manual_formation(self.ids, layout=layout).result(1)
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                         follower=(0., -.46, 0.)))
        self.assertEqual(state["formation_result"], "failed")
        self.assertFalse(self._wireless("follower"))

    def test_rejected_layout_packet_stops_the_whole_group(self):
        state = self._closing_row()
        pub = state["pubs"]["follower"]
        submit = pub.publish_without_callback
        def reject_nonzero(topic, payload, *args):
            if topic == RTC_TOPIC["WIRELESS_CONTROLLER"] and payload["lx"]:
                return False
            return submit(topic, payload, *args)
        with patch.object(pub, "publish_without_callback", side_effect=reject_nonzero):
            self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                             follower=(0., -.46, 0.)))
        self._assert_group_stopped(state)
        self.assertEqual(state["formation_packets"]["follower"],
                         sum(any(cmd.values()) for cmd in self._moves("follower")))

    def test_failed_neutral_still_attempts_stop_and_does_not_report_arrival(self):
        state = self._closing_row()
        pub = state["pubs"]["follower"]
        submit = pub.publish_without_callback
        def fail_neutral(topic, payload, *args):
            if topic == RTC_TOPIC["WIRELESS_CONTROLLER"] and not any(payload.values()):
                raise RuntimeError("neutral failed")
            return submit(topic, payload, *args)
        with patch.object(pub, "publish_without_callback", side_effect=fail_neutral):
            self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                             follower=(0., -.554, 0.)))
        self.assertEqual(state["formation_result"], "failed")
        self.assertTrue(any(topic == RTC_TOPIC["SPORT_MOD"] and
                            data["header"]["identity"]["api_id"] == SPORT_CMD["StopMove"]
                            for topic, data, *_ in pub.published))

    def test_brake_failure_is_returned_to_caller_and_disables_future_motion(self):
        state = self._hold()
        self.manager.update_manual_relative_position_input(self.ids, 0., .1, 0.).result(1)
        self.assertTrue(self._wait_until(lambda: state["moving"]))
        pub = state["pubs"]["follower"]
        submit = pub.publish_without_callback

        def reject_brake(topic, payload, *args):
            if topic == RTC_TOPIC["SPORT_MOD"] and payload["header"]["identity"]["api_id"] == SPORT_CMD["StopMove"]:
                return False
            return submit(topic, payload, *args)

        with patch.object(pub, "publish_without_callback", side_effect=reject_brake):
            result = self.manager.update_manual_relative_position_input(self.ids, 0., 0., 0.).result(1)
        self.assertIs(result, False)
        self.assertTrue(state["stop_failed"])
        self.assertIsNone(self.manager.manual_relative_slots(self.ids))
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None))
        self.assertTrue(state["hold_error"])
        self.assertEqual(self._moves("reference")[-1], {"x": 0., "y": 0., "z": 0.})
        self.assertEqual(self._moves("follower")[-1], {"x": 0., "y": 0., "z": 0.})

    def test_release_during_avoidance_restore_cannot_replay_manual_input(self):
        entered, resume = threading.Event(), threading.Event()

        async def delayed_restore(ids, enabled, **kwargs):
            if enabled:
                entered.set()
                await asyncio.to_thread(resume.wait, 2.)
            return set(ids)

        with patch.object(self.manager, "_set_formation_avoidance", side_effect=delayed_restore):
            state = self._hold()
            layout = {"reference": (0., 0., 0.), "follower": (0., .80, 0.)}
            self.manager.start_manual_formation(self.ids, layout=layout, disable_avoidance=True).result(1)
            self.assertTrue(self._wait_until(lambda: state["moving"]))
            self.manager.update_manual_relative_position_input(self.ids, 0., .25, 0.).result(1)
            try:
                self.assertTrue(entered.wait(1))
                self.manager.update_manual_relative_position_input(self.ids, 0., 0., 0.).result(1)
                counts = [len(self._moves(rid)) for rid in self.ids]
            finally:
                resume.set()
            self.assertTrue(self._wait_until(lambda: not state.get("formation_rebase_pending")))
            self.assertEqual([len(self._moves(rid)) for rid in self.ids], counts)
            self.assertEqual(state["drive_packets"], dict.fromkeys(self.ids, 0))

    def test_straighten_has_no_translation_and_stops_on_drift(self):
        initial = (0., 0., math.radians(7.))
        self._hold(follower=initial)
        self.manager.start_manual_formation(self.ids, straighten=True).result(1)
        self.assertTrue(self._wait_until(lambda: bool(self._moves("follower")), follower=initial))
        self.assertLess(self._moves("follower")[-1]["z"], 0)
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                         follower=(.06, 0., initial[2])))
        self.assertFalse(any(cmd["x"] or cmd["y"] for cmd in self._moves("follower")))
        self.assertEqual(self._moves("follower")[-1]["z"], 0)

    def test_near_row_requires_verified_avoidance_before_heading_alignment(self):
        follower = (-.07, -.30, math.radians(4.))
        state = self._hold(follower=follower)
        self.manager.start_manual_formation(self.ids, straighten=True).result(1)
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                         follower=follower))
        self.assertFalse(self._moves("follower"))
        self.assertIn("避障", state["hold_error"])
        self.assertNotIn("MCP", state["hold_error"])

    @patch.object(RobotManager, "avoidance_state", lambda self, rid: AvoidanceState(True, True, "verified"))
    def test_close_row_straightens_without_lateral_commands_or_orbit(self):
        initial = (-.038, -.407, math.radians(7.))
        state = self._hold(follower=initial)
        self.manager.start_manual_formation(self.ids, straighten=True).result(1)
        self.assertTrue(self._wait_until(lambda: bool(self._moves("follower")), follower=initial))
        turn = self._moves("follower")[-1]
        self.assertLess(turn["z"], 0.)
        self.assertLessEqual(abs(turn["z"]), math.radians(5.))
        self.assertTrue(self._wait_until(lambda: state["formation_result"] == "aligned",
                                         follower=(*initial[:2], 0.)))
        self.assertFalse(any(m["x"] or m["y"] for m in self._moves("follower")))

    @patch.object(RobotManager, "avoidance_state", lambda self, rid: AvoidanceState(True, True, "verified"))
    def test_close_row_target_40cm_stops_within_tolerance_before_boundary(self):
        initial = (-.0376, -.407, math.radians(2.82))
        state = self._hold(follower=initial, mcp=True)
        layout = {"reference": (0., 0., 0.), "follower": (0., .40, 0.)}
        self.manager.start_manual_formation(self.ids, layout=layout).result(1)
        self.assertTrue(self._wait_until(lambda: bool(self._moves("follower")), follower=initial))
        cmd = self._moves("follower")[-1]
        self.assertLess(cmd["y"], 0.)
        self.assertLessEqual(math.hypot(cmd["x"], cmd["y"]), .06 + 1e-9)
        self.assertTrue(self._wait_until(lambda: state["formation_result"] == "aligned",
                                         follower=(0., -.554, 0.)))
        self.assertEqual(self._moves("follower")[-1], {"x": 0., "y": 0., "z": 0.})

    @patch.object(RobotManager, "avoidance_state", lambda self, rid: AvoidanceState(True, True, "verified"))
    def test_close_manual_row_limits_both_and_stops_before_peer_closes_in(self):
        initial = (0., -.50, 0.)
        self._hold(follower=initial)
        self.manager.update_manual_relative_position_input(self.ids, 0., 1., 0.).result(1)
        self.assertTrue(self._wait_until(lambda: bool(self._moves("follower")), follower=initial))
        for rid in self.ids:
            self.assertAlmostEqual(self._moves(rid)[-1]["x"], .06)
        self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                         follower=(0., -.53, 0.)))
        for rid in self.ids:
            self.assertEqual(self._moves(rid)[-1], {"x": 0., "y": 0., "z": 0.})

    @patch.object(RobotManager, "avoidance_state", lambda self, rid: AvoidanceState(True, True, "verified"))
    def test_manual_pair_does_not_jump_in_speed_across_the_compact_boundary(self):
        baseline, error = .834, .182
        self._hold(follower=(0., baseline - 1., 0.))
        speeds = []
        for distance in (.804, .796, .804):
            lateral = (baseline**2 + distance**2 - error**2) / (2*baseline)
            position = (-math.sqrt(distance**2-lateral**2), lateral-1., 0.)
            self._publish_pose("reference")
            self._publish_pose("follower", *position)
            count = len(self._moves("follower"))
            self.manager.update_manual_relative_position_input(self.ids, 0., .60, 0.).result(1)
            self.assertTrue(self._wait_until(lambda: len(self._moves("follower")) > count,
                                             follower=position))
            speeds.append(max(math.hypot(m["x"], m["y"]) for m in
                              (self._moves(rid)[-1] for rid in self.ids)))
        self.assertLess(max(speeds), .02, speeds)
        self.assertLess(max(speeds) - min(speeds), .005, speeds)
        self.assertGreater(min(speeds), 0.)

    @patch.object(RobotManager, "avoidance_state", lambda self, rid: AvoidanceState(True, True, "verified"))
    def test_local_hold_reports_position_limit_separately_from_remote_requests(self):
        state = self._hold(follower=(0., -.166, 0.))
        self.manager.update_manual_relative_position_input(self.ids, 0., .6, 0.).result(1)
        with self.assertLogs("unitree.backend", level="WARNING") as log:
            self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                             follower=(-.20, -.235, 0.)))
        self.assertIn("20 cm", state["hold_error"])
        self.assertNotIn("MCP", state["hold_error"])
        self.assertIn("position_exceeded=True yaw_exceeded=False", " ".join(log.output))

    @patch.object(RobotManager, "avoidance_state", lambda self, rid: AvoidanceState(True, True, "verified"))
    def test_local_hold_reports_heading_limit_separately_from_position(self):
        state = self._hold(follower=(0., -.166, 0.))
        self.manager.update_manual_relative_position_input(self.ids, 0., .6, 0.).result(1)
        with self.assertLogs("unitree.backend", level="WARNING") as log:
            self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None,
                                             follower=(0., -.21, math.radians(15.1))))
        self.assertIn("15°", state["hold_error"])
        self.assertNotIn("MCP", state["hold_error"])
        self.assertIn("position_exceeded=False yaw_exceeded=True", " ".join(log.output))

    @patch.object(RobotManager, "avoidance_state", lambda self, rid: AvoidanceState(True, True, "verified"))
    def test_target_tolerance_cannot_end_adjustment_short_of_clearance(self):
        start = (0., -.23, math.radians(7))
        state = self._hold(follower=start)
        layout = {"reference": (0., 0., 0.), "follower": (0., .80, 0.)}
        self.manager.start_manual_formation(self.ids, layout=layout).result(1)
        self.assertTrue(self._wait_until(lambda: bool(self._moves("follower")), follower=start))
        self.assertGreater(self._moves("follower")[-1]["y"], 0.)
        self.assertEqual(self._moves("follower")[-1]["z"], 0.)
        self.assertIsNone(state["formation_result"])
        self.assertTrue(self._wait_until(lambda: state["formation_result"] == "aligned",
                                         follower=(0., -.19, 0.)))

    def test_remote_drive_limits_correction_and_stops_on_avoidance_loss(self):
        with patch.object(self.manager, "avoidance_state",
                          return_value=AvoidanceState(True, True, "verified")) as avoidance:
            self._hold(mcp=True)
            self.manager.update_manual_relative_position_input(self.ids, .2, 0., 0.).result(1)
            self.assertTrue(self._wait_until(lambda: bool(self._moves("follower")),
                                             follower=(0., .12, math.radians(12.))))
            cmd = self._moves("follower")[-1]
            self.assertGreater(math.hypot(cmd["x"], cmd["y"]), .10)
            self.assertLessEqual(math.hypot(cmd["x"], cmd["y"]), .12 + 1e-9)
            self.assertLessEqual(abs(cmd["z"]), math.radians(8.))
            avoidance.return_value = AvoidanceState(False, False, "verified")
            self.assertTrue(self._wait_until(lambda: self.manager._manual_hold_state is None))
            for rid in self.ids:
                self.assertEqual(self._moves(rid)[-1], {"x": 0., "y": 0., "z": 0.})

    def test_skewed_feedback_blocks_slots_and_motion(self):
        state = self._hold()
        state["pose_times"]["follower"] -= .30
        self.assertIsNone(self.manager.manual_relative_slots(self.ids))
        with self.assertRaises(RuntimeError):
            self.manager.start_manual_formation(self.ids, straighten=True).result(1)
        self.assertFalse(self._moves("follower"))

    def test_replayed_odometry_cannot_renew_a_remote_slot(self):
        state = self._hold(mcp=True)
        topic = RTC_TOPIC["LIDAR_LOCALIZATION_ODOM"]
        callback = self.robots["follower"].conn.datachannel.pub_sub.subscriptions[topic]
        stamp = {"sec": 456, "nanosec": 123456789}
        packet = {"header": {"frame_id": "odom", "stamp": stamp},
                  "pose": {"position": [0., 0., 0.], "yaw": 0.}}
        callback(packet)
        self.manager._submit(asyncio.sleep(0)).result(1)
        original = state["pose_times"]["follower"]
        for _ in range(8):
            time.sleep(.045)
            self._publish_pose("reference")
            callback(packet)
        self.manager._submit(asyncio.sleep(0)).result(1)
        self.assertEqual(original, state["pose_times"]["follower"])
        self.assertIsNone(self.manager.manual_relative_slots(self.ids))

    def test_cancel_while_awaiting_avoidance_never_dispatches_a_stale_target(self):
        entered, resume = threading.Event(), threading.Event()

        async def delayed(*args, **kwargs):
            entered.set()
            await asyncio.to_thread(resume.wait, 2)
            return set()

        with patch.object(self.manager, "_set_formation_avoidance", side_effect=delayed):
            state = self._hold()
            layout = {"reference": (0., 0., 0.), "follower": (0., .80, 0.)}
            self.manager.start_manual_formation(
                self.ids, layout=layout, disable_avoidance=True).result(1)
            self.assertTrue(entered.wait(1))
            self.manager.cancel_manual_formation(self.ids).result(1)
            resume.set()
            time.sleep(.13)
            self.assertIsNone(state["formation_spec"])
            self.assertFalse(self._moves("follower"))

    def test_formation_temporarily_disables_and_restores_follower_avoidance(self):
        class Session:
            def __init__(self):
                self.state = AvoidanceState(True, True, "verified")
                self.calls = []

            async def configure(self, enabled):
                self.calls.append(enabled)
                self.state = AvoidanceState(enabled, enabled, "verified")
                return self.state

        sessions = {}
        for rid, robot in self.robots.items():
            session = Session()
            robot._avoidance_session = session
            robot._avoidance_conn = robot.conn
            sessions[rid] = session
        layout = {
            "reference": (0.0, 0.0, 0.0),
            "follower": (0.0, 0.8, 0.0),
        }
        with patch.multiple(
                "backend",
                _AUTO_CORRECTION_IDLE_S=1000.0,
                _AUTO_CORRECTION_INTERVAL_S=1000.0):
            startup = self.manager.start_manual_formation(
                self.ids, layout=layout, disable_avoidance=True)
            self._wait_for_subscriptions()
            self._publish_pose("reference")
            self._publish_pose("follower")
            self.assertEqual(startup.result(timeout=2), "manual")
            deadline = time.monotonic() + 2.0
            while (time.monotonic() < deadline
                   and not sessions["follower"].calls):
                self._publish_pose("reference")
                self._publish_pose("follower")
                time.sleep(0.02)
            self.assertEqual(sessions["follower"].calls, [False])
            self.assertEqual(sessions["reference"].calls, [])
            self.assertTrue(self._wait_until(
                lambda: (state := self.manager._manual_hold_state) is not None
                and state.get("formation_spec") is None
                and state.get("formation_result") == "aligned",
                follower=(0.0, -0.2, 0.0)))
            self.assertEqual(sessions["follower"].calls, [False, True])

    def test_formation_logs_start_progress_commands_and_completion(self):
        layout = {
            "reference": (0.0, 0.0, 0.0),
            "follower": (0.0, 0.8, 0.0),
        }
        with patch.multiple(
                "backend",
                _AUTO_CORRECTION_IDLE_S=1000.0,
                _AUTO_CORRECTION_INTERVAL_S=1000.0), \
                self.assertLogs("unitree.backend", level="INFO") as captured:
            startup = self.manager.start_manual_formation(
                self.ids, layout=layout)
            self._wait_for_subscriptions()
            self._publish_pose("reference")
            self._publish_pose("follower")
            self.assertEqual(startup.result(timeout=2), "manual")
            deadline = time.monotonic() + 2.0
            issued = False
            while time.monotonic() < deadline:
                self._publish_pose("reference")
                self._publish_pose("follower")
                if any(any(abs(value) > 1e-6 for value in move.values())
                       for move in self._moves("follower")):
                    issued = True
                    break
                time.sleep(0.02)
            self.assertTrue(issued)
            self.assertTrue(self._wait_until(
                lambda: (state := self.manager._manual_hold_state) is not None
                and state.get("formation_spec") is None
                and state.get("formation_result") == "aligned",
                follower=(0.0, -0.2, 0.0)))
        text = "\n".join(captured.output)
        self.assertIn("主界面队形自动调整开始", text)
        self.assertIn("主界面队形接管控制", text)
        self.assertIn("普通相对位置修正已暂停", text)
        self.assertIn("channel=wireless_joystick", text)
        self.assertIn("主界面队形跟踪", text)
        self.assertIn("followers=", text)
        self.assertIn("主界面队形自动调整完成", text)
        self.assertIn("主界面队形退出，恢复普通相对位置修正", text)
        self.assertIn("last_commands=", text)

    def test_formation_waits_for_running_auto_correction_before_moving(self):
        started = threading.Event()
        release = threading.Event()

        async def blocking_correction(_state):
            started.set()
            await asyncio.to_thread(release.wait)

        try:
            with patch.multiple(
                    "backend",
                    _AUTO_CORRECTION_IDLE_S=0.0,
                    _AUTO_CORRECTION_INTERVAL_S=0.0), \
                    patch.object(self.manager, "_auto_correction_streams_free",
                                 return_value=True), \
                    patch.object(self.manager, "_auto_correct_relative_position",
                                 side_effect=blocking_correction):
                startup = self.manager.start_manual_relative_position_hold(
                    self.ids, "reference")
                self._wait_for_subscriptions()
                self._publish_pose("reference")
                self._publish_pose("follower", yaw=math.pi / 2)
                self.assertEqual(startup.result(timeout=2), "manual")
                self.assertTrue(started.wait(2.0))

                apply = self.manager.start_manual_formation(
                    self.ids, straighten=True)
                self.assertEqual(apply.result(timeout=1), "manual")
                deadline = time.monotonic() + 0.4
                while time.monotonic() < deadline:
                    self._publish_pose("reference")
                    self._publish_pose("follower", yaw=math.pi / 2)
                    time.sleep(0.02)
                self.assertEqual(self._moves("follower"), [])

                release.set()
                deadline = time.monotonic() + 2.0
                turn = None
                while time.monotonic() < deadline:
                    self._publish_pose("reference")
                    self._publish_pose("follower", yaw=math.pi / 2)
                    turns = [entry for entry in self._moves("follower")
                             if entry.get("z", 0.0) < -0.05]
                    if turns:
                        turn = turns[-1]
                        break
                    time.sleep(0.02)
                self.assertIsNotNone(turn)
                self.assertTrue(self._wait_until(
                    lambda: (state := self.manager._manual_hold_state) is not None
                    and state.get("formation_spec") is None
                    and state.get("formation_result") == "aligned",
                    follower=(0.0, 0.0, 0.0)))
        finally:
            release.set()

    def test_layout_can_be_applied_while_manual_hold_is_already_running(self):
        layout = {
            "reference": (0.0, 0.0, 0.0),
            "follower": (0.0, 0.8, 0.0),
        }
        with patch.multiple(
                "backend",
                _AUTO_CORRECTION_IDLE_S=1000.0,
                _AUTO_CORRECTION_INTERVAL_S=1000.0):
            startup = self.manager.start_manual_relative_position_hold(
                self.ids, "reference")
            self._wait_for_subscriptions()
            self._publish_pose("reference")
            self._publish_pose("follower")
            self.assertEqual(startup.result(timeout=2), "manual")
            current_slots = self.manager.manual_relative_slots(self.ids)
            self.assertIsNotNone(current_slots)
            self.assertAlmostEqual(current_slots["reference"].left_m, 0.0)
            self.assertAlmostEqual(current_slots["follower"].left_m, 1.0, places=3)

            apply = self.manager.start_manual_formation(
                self.ids, layout=layout)
            self.assertEqual(apply.result(timeout=1), "manual")
            deadline = time.monotonic() + 2
            move = None
            while time.monotonic() < deadline:
                self._publish_pose("reference")
                self._publish_pose("follower")
                moves = [entry for entry in self._moves("follower")
                         if entry.get("y", 0.0) < -0.05]
                if moves:
                    move = moves[-1]
                    break
                time.sleep(0.02)
            self.assertIsNotNone(move)
            self.assertLess(move["y"], -0.05)
            self.assertTrue(self._wait_until(
                lambda: (state := self.manager._manual_hold_state) is not None
                and state.get("formation_spec") is None
                and state.get("formation_result") == "aligned",
                follower=(0.0, -0.2, 0.0)))

    def test_straighten_applied_to_active_hold_rotates_follower(self):
        with patch.multiple(
                "backend",
                _AUTO_CORRECTION_IDLE_S=1000.0,
                _AUTO_CORRECTION_INTERVAL_S=1000.0):
            startup = self.manager.start_manual_relative_position_hold(
                self.ids, "reference")
            self._wait_for_subscriptions()
            self._publish_pose("reference")
            self._publish_pose("follower", yaw=math.pi / 2)
            self.assertEqual(startup.result(timeout=2), "manual")

            apply = self.manager.start_manual_formation(
                self.ids, straighten=True)
            self.assertEqual(apply.result(timeout=1), "manual")
            deadline = time.monotonic() + 2
            turn = None
            while time.monotonic() < deadline:
                self._publish_pose("reference")
                self._publish_pose("follower", yaw=math.pi / 2)
                turns = [entry for entry in self._moves("follower")
                         if entry.get("z", 0.0) < -0.05]
                if turns:
                    turn = turns[-1]
                    break
                time.sleep(0.02)
            self.assertIsNotNone(turn)
            self.assertLess(turn["z"], -0.05)

            self.assertTrue(self._wait_until(
                lambda: (state := self.manager._manual_hold_state) is not None
                and state.get("formation_spec") is None
                and state.get("formation_result") == "aligned",
                follower=(0.0, 0.0, 0.0)))
            state = self.manager._manual_hold_state
            self.assertEqual(state["formation_result"], "aligned")


if __name__ == "__main__":
    unittest.main()
