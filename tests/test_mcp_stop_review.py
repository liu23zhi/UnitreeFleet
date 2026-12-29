"""Synthetic post-brake samples through the desktop's in-process fleet tools.

The two channels are fakes. There is no listener, device discovery or WebRTC
connection. Feeding the raw callbacks lets us insert frames between hold ticks.
"""
import math
import time
import unittest
from unittest.mock import patch

import test_mcp_fleet as fixtures


class StopReviewTests(unittest.TestCase):
    def setUp(self):
        # Compose the fixture instead of inheriting and re-running its tests.
        self.fleet = fixtures.FleetControlTests()
        self.fleet.app = fixtures.QApplication.instance() or fixtures.QApplication([])
        self.addCleanup(self.fleet.doCleanups)
        self.fleet.setUp()
        self.call = self.fleet.call
        self.pubs = {rid: robot.conn.datachannel.pub_sub
                     for rid, robot in self.fleet.manager.robots.items()}

    def start(self, yaw_deg=0.):
        self.call("select_pair", fixtures.PAIR)
        self.fleet.manager.set_ground_alignment(
            "b", {"b": (0., 0., 0., 0.), "a": (0., .64, 0., math.radians(yaw_deg))},
            dict.fromkeys("ab", "odom"))
        self.call("start_hold", fixtures.PAIR)
        self.fleet.wait_until(lambda: self.status()["hold"] == "ready")

    def status(self):
        self.fleet.app.processEvents()
        return self.call("fleet_status", {})

    def pose(self, rid, x=0., y=0.):
        callback = self.pubs[rid].subscriptions.get(fixtures.RTC_TOPIC["LIDAR_LOCALIZATION_ODOM"])
        if callback:
            callback({"header": {"frame_id": "odom"}, "pose": {"pose": {
                "position": {"x": x, "y": y, "z": 0.},
                "orientation": {"x": 0., "y": 0., "z": 0., "w": 1.},
            }}})

    def sticks(self):
        return {rid: [p for topic, p, *_ in pub.published
                      if topic == fixtures.RTC_TOPIC["WIRELESS_CONTROLLER"]]
                for rid, pub in self.pubs.items()}

    def test_already_aligned_observes_both_without_claiming_a_brake(self):
        self.start(yaw_deg=.74)
        started = time.monotonic()
        self.call("straighten_pair", fixtures.PAIR)
        self.fleet.wait_until(lambda: self.status()["last_task"]["status"] != "pending")
        status = self.status()
        motion = status["last_motion"]
        self.assertGreaterEqual(time.monotonic() - started, .40)
        self.assertEqual(motion["status"], "ok")
        self.assertIn("未发送非零运动指令", motion["message"])
        self.assertIsNone(motion["brake_submitted"])
        self.assertTrue(motion["stationary_feedback"])
        self.assertTrue(all(r["feedback_updated"] and r["packets"] == 0
                            for r in motion["robots"].values()))
        self.assertEqual(self.sticks(), {"a": [], "b": []})
        self.assertEqual(status["hold"], "ready")

    def test_delayed_qt_poll_cannot_erase_an_already_verified_stop(self):
        with patch("backend._MCP_ALIGN_STALL_S", .15):
            self.start()
            self.call("adjust_formation", dict(fixtures.PAIR, forward_m=0., left_m=.708, yaw_deg=0.))
            # Only the asyncio worker runs until the controller finishes
            # verification. Qt cannot snapshot the outcome in this interval.
            self.fleet.control.job.result(timeout=1)
            state = self.fleet.manager._manual_hold_state
            deadline = time.monotonic() + 3.
            while state["formation_spec"] is not None and time.monotonic() < deadline:
                self.pose("a")
                self.pose("b")
                time.sleep(.01)
            self.assertIsNone(state["formation_spec"])
            self.assertEqual(state["formation_result"], "stalled")
        stopped = self.sticks()
        time.sleep(.18)  # longer than the observer's 150 ms freshness limit
        motion = self.status()["last_motion"]
        self.assertEqual(motion["status"], "failed")
        self.assertTrue(motion["brake_submitted"])
        self.assertTrue(motion["stationary_feedback"])
        self.assertTrue(all(r["pose_age_s"] <= .15 for r in motion["robots"].values()))
        self.assertEqual(self.sticks(), stopped)

    def check_interrupted_window(self, *, gap):
        # Speed up the simulated stall, leaving all observation clocks intact.
        with patch("backend._MCP_ALIGN_STALL_S", .15):
            self.start()
            self.call("adjust_formation", dict(fixtures.PAIR, forward_m=0., left_m=.708, yaw_deg=0.))
            self.fleet.wait_until(lambda: self.status()["last_motion"]["brake_submitted"] is True)
        stopped = self.sticks()
        self.assertTrue(any(any(p.values()) for p in stopped["a"]))
        self.assertFalse(any(stopped["a"][-1].values()))
        start = time.monotonic()
        while time.monotonic() - start < .50:
            self.pose("b")
            # A gap shorter than the hold's 250 ms skew limit can still
            # invalidate the 200 ms continuity criterion for stopping.
            if not gap or time.monotonic() - start < .28:
                self.pose("a")
            self.assertNotEqual(self.status()["hold"], "ready")
            time.sleep(.005)
        if not gap:
            # A 4 mm excursion and return inside one 50 ms controller tick.
            self.pose("a", y=.004)
        resumed = time.monotonic()
        self.pose("a")
        self.fleet.wait_until(lambda: self.status()["hold"] == "ready")
        self.assertGreaterEqual(time.monotonic() - resumed, .40)
        motion = self.status()["last_motion"]
        self.assertEqual(motion["status"], "failed")
        self.assertIn("停滞", motion["message"])
        self.assertTrue(motion["stationary_feedback"])
        self.assertEqual(self.sticks(), stopped)

    def test_220_ms_single_peer_gap_restarts_the_stop_window(self):
        self.check_interrupted_window(gap=True)

    def test_four_mm_transient_between_ticks_restarts_the_stop_window(self):
        self.check_interrupted_window(gap=False)

    def run_rocking_stop(self, *, take_over):
        self.start()
        self.call("drive_distance", dict(fixtures.PAIR, forward_m=-.05))
        travel = self.fleet.control._travel_run
        deadline = time.monotonic() + 5
        stopped = None
        while time.monotonic() < deadline:
            now = time.monotonic()
            progress = min(.039, (now - travel.started) * .06) if travel.started else 0.
            jitter = 0.
            if travel.braked is not None:
                # The trailing robot stops short. A 4 mm peak-to-peak wobble
                # fits PairTravel's 6 mm band but fails the 3 mm quiet check.
                progress = .039
                jitter = .002 if int((now - travel.braked) * 10) % 2 else -.002
            self.pose("b", x=-progress)
            self.pose("a", x=-.8 * progress + jitter)
            status = self.status()
            if stopped is None and status["last_motion"]["brake_submitted"] is True:
                # PairTravel.braked is set just before the backend publishes
                # the zero packets. Take a snapshot only after submission.
                stopped = self.sticks()
                for packets in stopped.values():
                    self.assertTrue(any(any(packet.values()) for packet in packets))
                    self.assertFalse(any(packets[-1].values()))
            self.assertNotEqual(status["hold"], "ready")
            if status["travel"]["phase"] == "failed":
                if take_over or status["last_task"]["status"] != "pending":
                    break
            time.sleep(.01)
        else:
            self.fail("the failed travel did not finish its bounded review")
        self.assertEqual(status["travel"]["failure_code"], "settled_off_target")
        self.assertIsNotNone(stopped)
        if take_over:
            self.assertEqual(status["last_task"]["status"], "pending")
        else:
            self.assertEqual(status["last_motion"]["status"], "failed")
            self.assertFalse(status["last_motion"]["stationary_feedback"])
            self.assertIn(status["hold"], ("blocked", "off"))
            with self.assertRaises(fixtures.ToolError):
                self.call("drive_hold", fixtures.DRIVE)
        start = time.monotonic()
        self.call("stop", {})
        self.fleet.wait_until(lambda: self.fleet.manager._manual_hold_state is None, timeout=.35)
        self.assertLess(time.monotonic() - start, .40)
        final = self.status()
        self.assertEqual(final["hold"], "off")
        self.assertEqual(final["travel"]["failure_code"], "settled_off_target")
        self.assertEqual(final["last_motion"]["status"], "failed")
        self.assertEqual(self.sticks(), stopped)

    def test_failed_distance_while_still_rocking_blocks_the_next_move(self):
        self.run_rocking_stop(take_over=False)

    def test_stop_during_failed_distance_review_returns_without_waiting(self):
        self.run_rocking_stop(take_over=True)
