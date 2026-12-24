import asyncio
import json
import logging
import math
import os
import threading
import time
import unittest
from unittest.mock import AsyncMock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt6.QtWidgets import QApplication

with patch("logging.handlers.RotatingFileHandler",
           return_value=logging.NullHandler()):
    from backend import (
        ROBOT_TYPE_GO2, STATUS_CONNECTED, RobotInfo, RobotManager,
        _FORMATION_CRUISE_SPEED_MPS, _FORMATION_JOYSTICK_YAW_RATE_RAD_S,
    )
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
        callback = self.robots[robot_id].conn.datachannel.pub_sub.subscriptions[
            RTC_TOPIC["LIDAR_LOCALIZATION_ODOM"]]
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
            "follower": (0.0, 0.5, 0.0),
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

    def test_completed_formation_locks_out_background_point_cloud_correction(self):
        layout = {
            "reference": (0.0, 0.0, 0.0),
            "follower": (0.0, 0.8, 0.0),
        }
        with patch.multiple(
                "backend",
                _AUTO_CORRECTION_IDLE_S=0.0,
                _AUTO_CORRECTION_INTERVAL_S=0.0), \
                patch.object(self.manager, "_auto_correct_relative_position",
                             new_callable=AsyncMock) as auto:
            startup = self.manager.start_manual_formation(
                self.ids, layout=layout)
            self._wait_for_subscriptions()
            self._publish_pose("reference")
            self._publish_pose("follower", y=0.0)
            self.assertEqual(startup.result(timeout=2), "manual")
            self.assertTrue(self._wait_until(
                lambda: (state := self.manager._manual_hold_state) is not None
                and state.get("formation_spec") is None
                and state.get("formation_result") == "aligned",
                follower=(0.0, -0.2, 0.0)))
            state = self.manager._manual_hold_state
            self.assertTrue(state["formation_target_locked"])
            self.assertFalse(self.manager._auto_correction_allowed(state))
            deadline = time.monotonic() + 0.2
            while time.monotonic() < deadline:
                self._publish_pose("reference")
                self._publish_pose("follower", y=-0.2)
                time.sleep(0.02)
            auto.assert_not_called()

            second = self.manager.start_manual_formation(
                self.ids, layout={
                    "reference": (0.0, 0.0, 0.0),
                    "follower": (0.0, 0.95, 0.0),
                })
            self.assertEqual(second.result(timeout=2), "manual")
            self.assertFalse(state["formation_target_locked"])
            self.assertIsNotNone(state["formation_spec"])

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
