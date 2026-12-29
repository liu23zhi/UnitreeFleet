"""Exercise real control widgets + backend with fake transports and synthetic odometry."""
import json
import math
import os
import time
import unittest
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt6.QtWidgets import QApplication, QWidget
from test_relative_position_backend import _FakeRobot
from unitree_webrtc_connect.constants import RTC_TOPIC, SPORT_CMD

from backend import (
    ROBOT_TYPE_G1,
    ROBOT_TYPE_GO2,
    STATUS_CONNECTED,
    RobotInfo,
    RobotManager,
)
from fleet_mcp import ToolError, validate
from go2_avoidance import AvoidanceState
from lidar_mapping import PlanarPosePreview
from main_window import ControlPanel, LogPanel, RobotListPanel
from mcp_fleet import FleetControl

PAIR = dict(reference_id="b", follower_id="a")
DRIVE = dict(**PAIR, forward_mps=.08, left_mps=.06, duration_ms=200)
TRAVEL = dict(**PAIR, forward_m=-.1)
ADJUST = dict(**PAIR, forward_m=0., left_m=1.1, yaw_deg=0.)
MOTION_CALLS = (("drive_hold", DRIVE), ("drive_distance", TRAVEL),
                ("adjust_formation", ADJUST), ("straighten_pair", PAIR))


class FleetControlTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        window = QWidget()
        self.manager = manager = window._manager = RobotManager()
        self.addCleanup(manager._thread.join, timeout=3)
        self.addCleanup(manager.shutdown)
        self.config = window._config = Mock()
        self.config.get_saved_configs.return_value = [
            {"name": "组合", "robots": [
                dict(name="A", robot_type=ROBOT_TYPE_GO2, ip="192.168.0.1", token="private"),
                dict(name="C", robot_type=ROBOT_TYPE_G1, ip="192.168.0.3", aes_128_key="private"),
            ]}]
        self.devices = window._list_panel = RobotListPanel(manager, self.config, window)
        self.panel = window._control_panel = ControlPanel(manager, LogPanel(window), window)
        self.devices.selectionChanged.connect(self.panel.on_selection_changed)
        self.control = FleetControl(window)
        self.avoidance = Mock(return_value=AvoidanceState(status="verified", actual=True))
        manager.avoidance_state = self.avoidance
        self.panel.manual_control_requested.connect(self.control.take_over)
        self.call = self.control.dispatch
        self.addCleanup(window.close)
        self.addCleanup(self.control.stop)
        for i, rid in enumerate("ab", 1):
            robot = RobotInfo(rid, rid.upper(), ROBOT_TYPE_GO2, ip=f"192.168.0.{i}", token="private")
            robot.status, robot.conn = STATUS_CONNECTED, _FakeRobot(rid)
            manager.robots[rid] = robot
            manager.robot_added.emit(rid)

    def test_mixed_preset_reuses_existing_and_never_exports_secrets(self):
        with patch.object(self.manager, "add_robot", return_value="c") as add:
            result = self.call("connect_preset", dict(name_in_app="组合"))
            self.assertEqual(result["robot_ids"], ["a", "c"])
            self.assertEqual(add.call_args.kwargs["robot_type"], ROBOT_TYPE_G1)
        self.assertNotIn("private", json.dumps(self.call("fleet_status", {})))
        with self.assertRaises(ToolError):
            self.call("connect_preset", dict(name_in_app="unknown"))

    def test_duplicate_preset_and_physical_alias_cannot_control_one_robot_twice(self):
        entries = self.config.get_saved_configs.return_value[0]["robots"]
        entries.append(dict(entries[-1]))
        with patch.object(self.manager, "add_robot") as add, self.assertRaises(ToolError):
            self.call("connect_preset", dict(name_in_app="组合"))
        add.assert_not_called()
        self.manager.robots["a"].ip = self.manager.robots["b"].ip
        with self.assertRaises(ToolError):
            self.call("select_pair", PAIR)

    def test_requires_connected_selection_and_cannot_take_local_control(self):
        for name in ("refresh_avoidance", "start_hold", "calibrate_pair"):
            with self.assertRaises(ToolError):
                self.call(name, PAIR)
        self.panel._precision_future = object()
        with self.assertRaises(ToolError):
            self.call("select_pair", PAIR)
        self.panel._precision_future = None
        self.call("select_pair", PAIR)
        self.assertEqual(self.panel._robot_ids, ["a", "b"])
        with patch.object(self.manager, "refresh_avoidance") as refresh:
            self.call("refresh_avoidance", PAIR)
            self.assertEqual(refresh.call_count, 2)
        with self.assertRaises(ToolError):
            self.call("start_hold", PAIR)
        with self.assertRaises(ToolError):
            self.call("drive_hold", DRIVE)

    def emit(self, rid, callback, points, *, center=(0., 0., .3), yaw=0., age=0., frame="odom"):
        now = time.monotonic()
        callback(np.asarray(points), SimpleNamespace(
            frame_id=frame, robot_center=center, pose=(*center, yaw) if yaw is not None else None,
            captured_monotonic=now - age, received_monotonic=now,
            connection=self.manager.robots[rid].conn))

    async def capture(self, rid, callback):
        self.emit(rid, callback, [[0., 0., .1]])
        grid = [[2. + .2 * i, .2 * j, .3 + .1 * (i % 3)]
                for i in range(8) for j in range(8)]
        self.emit(rid, callback, [[0., 0., .1], *grid])

    def run_calibration(self, args=PAIR):
        self.call("calibrate_pair", args)
        self.wait_until(lambda: not self.control.job or self.control.job.done(), timeout=6)
        return self.call("fleet_status", {})

    def test_calibration_requires_two_consistent_reciprocal_windows(self):
        self.call("select_pair", PAIR)

        fit = PlanarPosePreview(((0., 1., 0., 0.),), reciprocal=True)
        other = PlanarPosePreview(((0., 1.05, 0., 0.),), reciprocal=True)
        with (patch.multiple("mcp_fleet", _AUTO_CORRECTION_MIN_FRAMES=2,
                             _AUTO_CORRECTION_MIN_POINTS=1),
              patch.object(self.manager, "_attach_lidar_preview", side_effect=self.capture),
              patch.object(self.manager, "_detach_lidar_preview") as detach,
              patch("mcp_fleet.estimate_planar_preview", side_effect=[fit, other, fit, fit])):
            for expected in ("failed", "ok"):
                status = self.run_calibration()
                self.assertEqual(status["last_task"]["status"], expected)
                self.assertEqual(status["calibrated"], expected == "ok")
            self.assertEqual(detach.call_count, 8)
        self.assertEqual(self.manager.ground_alignment[0], "b")
        self.assertFalse(self.panel._manual_hold_check.isChecked())

    def test_body_frame_agreement_across_independent_odometry_and_weak_view_rejection(self):
        self.call("select_pair", PAIR)
        path = Path(__file__).parent / "testdata/pointcloud/20261229-updates.npz"

        async def attach(rid, callback):
            key = f"{next(windows)}{int(rid == 'a')}"
            x, y, z, yaw = data["pose" + key]
            for points in ([[0., 0., 0.]], data["points" + key]):
                self.emit(rid, callback, points, center=(x, y, z), yaw=yaw)

        with (np.load(path) as data,
              patch.multiple("mcp_fleet", _AUTO_CORRECTION_MIN_FRAMES=2, _AUTO_CORRECTION_CAPTURE_S=0),
              patch.object(self.manager, "_attach_lidar_preview", side_effect=attach),
              patch.object(self.manager, "_detach_lidar_preview")):
            windows = iter((0, 0, 1, 1))
            result = self.run_calibration(dict(**PAIR, follower_side="left"))
            self.assertTrue(result["calibrated"], result)
            report = result["calibration"]
            self.assertEqual(report["side"], "left")
            self.assertTrue(.55 < report["distance_m"] < .8)
            self.assertLess(abs(report["slot"]["yaw_deg"]), 8)
            self.assertLessEqual(report["position_delta_m"], .03)
            self.assertLessEqual(report["yaw_delta_deg"], 1.5)
            self.assertGreaterEqual(report["age_s"], 0)
            saved = self.manager.ground_alignment
            for second in (2, 3):
                windows = iter((0, 0, second, second))
                result = self.run_calibration()
                self.assertFalse(result["calibrated"])
                self.assertIsNone(result["calibration"])
                self.assertIn("第 2 轮", result["last_task"]["message"])
                self.assertIn("新增", result["last_task"]["message"])
                self.assertEqual(saved, self.manager.ground_alignment)
                with self.assertRaisesRegex(ToolError, "停用旧校准"):
                    self.call("start_hold", PAIR)

    def test_reject_motion_missing_heading_stale_and_replayed_frames(self):
        self.call("select_pair", PAIR)

        async def attach(rid, cb):
            self.emit(rid, cb, [[0., 0., .1]])
            self.emit(rid, cb, points, **options)

        with (patch.multiple("mcp_fleet", _AUTO_CORRECTION_MIN_FRAMES=2,
                             _AUTO_CORRECTION_MIN_POINTS=1, _AUTO_CORRECTION_CAPTURE_S=0),
              patch.object(self.manager, "_attach_lidar_preview", side_effect=attach),
              patch.object(self.manager, "_detach_lidar_preview") as detach,
              patch("mcp_fleet.estimate_planar_preview") as solve):
            for options in (dict(yaw=None), dict(yaw=math.radians(2)), dict(age=2),
                            dict(frame="map"), dict(center=(.03, 0., .3)), {}):
                points = [[.1 if options else 0., 0., .1]]
                result = self.run_calibration()
                self.assertIn("第 1 轮基准机", result["last_task"]["message"])
                self.assertIn("新增 0 点", result["last_task"]["message"])
            self.assertEqual(detach.await_count, 6)
            solve.assert_not_called()

    def test_dense_capture_uses_full_explicit_budget_and_resets_after_gap(self):
        self.call("select_pair", PAIR)
        for invalid in (True, 4499, 12001, 5500.5):
            self.assertFalse(validate("calibrate_pair", dict(**PAIR, capture_ms=invalid)))
        self.assertTrue(validate("calibrate_pair", dict(**PAIR, capture_ms=12000)))
        now = [100.]
        clock = Mock()
        clock.monotonic.side_effect = lambda: now[0]
        callbacks = {}

        def emit(rid, cb, start, n):
            cb(np.array([[float(i), 1., .5] for i in range(start, start+n)]),
               SimpleNamespace(frame_id="odom", robot_center=(0., 0., .3), pose=(0., 0., .3, 0.),
                               captured_monotonic=now[0], received_monotonic=now[0],
                               connection=self.manager.robots[rid].conn))

        async def attach(rid, cb):
            callbacks["pair"] = rid, cb
            emit(rid, cb, 0, 1)
            now[0] += .3
            emit(rid, cb, 0, 550)
            now[0] += 1.2
            emit(rid, cb, 0, 900)
            now[0] += .3
            emit(rid, cb, 0, 1950)

        async def step(_):
            now[0] += .3
            emit(*callbacks["pair"], 1950, 20)

        fit = PlanarPosePreview(((0., .7, 0., 0.),), reciprocal=True)
        with (patch("mcp_fleet.time", clock), patch("mcp_fleet.asyncio.sleep", side_effect=step),
              patch("mcp_fleet._AUTO_CORRECTION_MIN_FRAMES", 2),
              patch.object(self.manager, "_attach_lidar_preview", side_effect=attach),
              patch.object(self.manager, "_detach_lidar_preview"),
              patch("mcp_fleet.estimate_planar_preview", return_value=fit) as solve):
            result = self.run_calibration(dict(**PAIR, capture_ms=9000))
            self.assertTrue(result["calibrated"], result)
            self.assertEqual(len(result["calibration"]["samples"]), 4)
            for sample in result["calibration"]["samples"]:
                self.assertEqual(sample["gaps"], 1)
                self.assertGreaterEqual(sample["span_s"], 9.)
                self.assertEqual(sample["new_points"], 1070)
            for call in solve.call_args_list:
                for points in call.kwargs["recent_points"]:
                    self.assertEqual(points[:, 0].min(), 900.)

    def test_side_check_and_cancel_disable_only_the_old_alignment(self):
        self.calibrate()
        original = self.manager.ground_alignment
        with (patch.multiple("mcp_fleet", _AUTO_CORRECTION_MIN_FRAMES=2, _AUTO_CORRECTION_MIN_POINTS=1),
              patch.object(self.manager, "_attach_lidar_preview", side_effect=self.capture),
              patch.object(self.manager, "_detach_lidar_preview"),
              patch("mcp_fleet.estimate_planar_preview") as solve):
            for pose in ((0., -.7, 0., 0.), (-.96, .5, 0., .24), (0., .7, 0., .3)):
                solve.return_value = PlanarPosePreview((pose,), reciprocal=True)
                result = self.run_calibration(dict(**PAIR, follower_side="left"))
                self.assertIn("同向横排", result["last_task"]["message"])
                self.assertFalse(result["calibrated"])
                self.assertEqual(self.manager.ground_alignment, original)
            self.assertEqual(solve.call_count, 6)
        self.calibrate()
        self.assertTrue(self.call("fleet_status", {})["calibrated"])
        with patch.object(self.manager, "_attach_lidar_preview"), patch.object(self.manager, "_detach_lidar_preview"):
            self.call("calibrate_pair", PAIR)
            self.call("stop", {})
            with self.assertRaisesRegex(ToolError, "已取消"):
                self.call("start_hold", PAIR)
        self.assertTrue(self.manager.can_hold_manual_relative_position(["a", "b"]))
        self.calibrate()
        self.assertTrue(self.call("fleet_status", {})["calibrated"])

    def capture_slot(self):
        self.call("select_pair", PAIR)
        pose = (.1, .85, 0., math.radians(6))
        with (patch.multiple("mcp_fleet", _AUTO_CORRECTION_MIN_FRAMES=2, _AUTO_CORRECTION_MIN_POINTS=1),
              patch.object(self.manager, "_attach_lidar_preview", side_effect=self.capture),
              patch.object(self.manager, "_detach_lidar_preview"),
              patch("mcp_fleet.estimate_planar_preview", return_value=PlanarPosePreview((pose,), reciprocal=True))):
            result = self.run_calibration(dict(**PAIR, follower_side="left"))
            self.assertTrue(result["calibrated"])

    def test_start_compares_the_inverted_slot_when_reference_is_swapped(self):
        self.capture_slot()
        self.call("start_hold", {"reference_id": "a", "follower_id": "b"})
        self.wait_until(lambda: self.call("fleet_status", {})["hold"] == "ready")
        result = self.call("fleet_status", {})
        self.assertEqual(result["side"], "right")
        self.assertAlmostEqual(result["slot"]["yaw_deg"], -6)
        self.assertEqual(set(result["pose_age_s"]), {"a", "b"})
        self.assertTrue(all(0 <= age <= .30 for age in result["pose_age_s"].values()))
        self.assertTrue(0 <= result["pose_skew_s"] <= .25)
        self.assertEqual(result["calibration"]["side"], "left")
        self.assertTrue(self.manager._manual_hold_state["mcp_control"])

    def test_first_feedback_disagrees_with_capture_and_stops_without_motion(self):
        self.capture_slot()
        self.call("start_hold", PAIR)
        self.offsets = {"a": -.11}
        self.wait_until(lambda: self.call("fleet_status", {})["last_task"]["status"] == "failed")
        status = self.call("fleet_status", {})
        self.assertIn("首帧", status["calibration_error"])
        self.assertFalse(status["calibrated"])
        self.assertEqual(status["hold"], "off")
        self.wait_until(lambda: self.manager._manual_hold_state is None)
        for robot in self.manager.robots.values():
            self.assertFalse(any(topic == RTC_TOPIC["WIRELESS_CONTROLLER"]
                                 for topic, *_ in robot.conn.datachannel.pub_sub.published))

    def test_avoidance_and_pose_required_before_every_motion_command(self):
        self.calibrate()
        self.avoidance.return_value = AvoidanceState(status="pending")
        with self.assertRaisesRegex(ToolError, "避障"):
            self.call("start_hold", PAIR)
        self.avoidance.return_value = AvoidanceState(status="verified", actual=True)
        self.start_hold()
        for reason in ("avoidance", "recovery", "feedback"):
            if reason == "avoidance":
                check = patch.object(self.avoidance, "return_value", AvoidanceState(status="verified", actual=False))
            elif reason == "recovery":
                check = patch.object(self.manager.robots["a"], "needs_recovery", True)
            else:
                check = patch.object(self.manager, "manual_relative_slots", return_value=None)
            with check:
                status = self.call("fleet_status", {})
                self.assertNotEqual(status["hold"], "ready")
                for name, args in MOTION_CALLS:
                    with self.assertRaises(ToolError):
                        self.call(name, args)

    def test_strict_hold_rechecks_avoidance_after_initial_telemetry(self):
        self.calibrate()
        self.call("start_hold", PAIR)
        self.avoidance.return_value = AvoidanceState(status="error")
        self.wait_until(lambda: not self.control.busy() and self.manager._manual_hold_state is None)
        self.assertEqual(self.control.last_task["status"], "failed")
        self.assertIn("避障", self.control.last_task["message"])
        self.assertFalse(any(self._joystick(rid) for rid in "ab"))

    def test_unverified_grant_expires_with_exact_pair_and_cannot_be_added_mid_hold(self):
        enabled = True
        self.control._allow_unverified_avoidance = lambda: enabled
        self.avoidance.return_value = AvoidanceState(status="unsupported")
        self.start_hold()
        state = self.manager._manual_hold_state
        grant = state["mcp_avoidance_grant"]
        self.assertTrue(grant())
        self.assertFalse(self.manager.mcp_avoidance_ready(["outside"], state))
        self.assertTrue(self.manager.mcp_avoidance_ready(["b", "a"], state))
        enabled = False
        self.assertEqual(self.call("fleet_status", {})["hold"], "blocked")
        for name, args in MOTION_CALLS:
            with self.assertRaisesRegex(ToolError, "避障"):
                self.call(name, args)
        self.call("stop", {})
        self.wait_until(lambda: self.manager._manual_hold_state is None)
        self.avoidance.return_value = AvoidanceState(True, True, "verified")
        self.start_hold()
        enabled = True
        self.avoidance.return_value = AvoidanceState(status="error")
        self.assertFalse(grant())
        self.assertEqual(self.call("fleet_status", {})["hold"], "blocked")
        self.assertFalse(any(self._joystick(rid) for rid in "ab"))

    def test_unverified_grant_cannot_override_pause_or_lost_telemetry(self):
        self.control._allow_unverified_avoidance = lambda: True
        self.avoidance.return_value = AvoidanceState(False, False, "verified")
        self.start_hold()
        with patch.object(self.manager, "manual_relative_slots", return_value=None):
            for name, args in MOTION_CALLS:
                with self.assertRaises(ToolError):
                    self.call(name, args)
        self.call("drive_hold", dict(DRIVE, duration_ms=800))
        self.wait_until(lambda: all(self._joystick(rid) for rid in "ab"))
        self.manager.set_relative_position_hold_paused("manual", "a", True).result(1)
        self.wait_until(lambda: all(not any(self._joystick(rid)[-1].values()) for rid in "ab"))
        self.wait_until(lambda: not self.control.job)
        self.assertEqual(self.control.last_task["status"], "failed")

    def test_straighten_is_bounded_and_uses_current_positions_with_avoidance(self):
        from formation_layout import FormationSlot
        with self.assertRaises(ToolError):
            self.call("straighten_pair", PAIR)
        self.start_hold()
        for slot in (FormationSlot(0., .399, 1.), FormationSlot(0., 1., -10.1)):
            with patch.object(self.manager, "manual_relative_slots", return_value={"a": slot}):
                with self.assertRaisesRegex(ToolError, "摆正|仅可观测"):
                    self.call("straighten_pair", PAIR)
        with patch.object(self.manager, "_apply_manual_formation_async",
                          wraps=self.manager._apply_manual_formation_async) as apply:
            self.assertEqual(self.call("straighten_pair", PAIR)["status"], "pending")
            self.wait_until(lambda: self.call("fleet_status", {})["last_task"]["status"] == "ok")
            apply.assert_awaited_once()
            state, spec = apply.await_args.args
            self.assertIs(state, self.manager._manual_hold_state)
            self.assertEqual(spec["mode"], "straighten")
            self.assertFalse(spec["disable_avoidance"])
            self.assertFalse(self.manager._formation_cancelled(spec))

    def test_measured_row_accepts_40cm_target_and_rejects_diagonal_overlap(self):
        self.call("select_pair", PAIR)
        self.manager.set_ground_alignment(
            "b", {"b": (0., 0., 0., 0.), "a": (-.0376, .593, 0., math.radians(2.82))},
            dict.fromkeys("ab", "odom"))
        self.call("start_hold", PAIR)
        self.wait_until(lambda: self.call("fleet_status", {})["hold"] == "ready")
        self.assertAlmostEqual(self.call("fleet_status", {})["distance_m"], .594, places=3)
        for x, y, yaw in ((0., .399, 0.), (0., .40, 4.), (-.1, .395, 0.)):
            with self.assertRaises(ToolError):
                self.call("adjust_formation", dict(**PAIR, forward_m=x, left_m=y, yaw_deg=yaw))
        self.assertEqual(self.call("adjust_formation",
                                   dict(**PAIR, forward_m=0., left_m=.4, yaw_deg=0.))["status"], "pending")
        self.call("stop", {})

    def test_close_side_by_side_hold_exposes_position_but_never_accepts_motion(self):
        self.call("select_pair", PAIR)
        self.manager.set_ground_alignment(
            "b", {"b": (0., 0., 0., 0.), "a": (-.0376, .39, 0., math.radians(2.82))},
            dict.fromkeys("ab", "odom"))
        self.call("start_hold", PAIR)
        self.wait_until(lambda: self.call("fleet_status", {}).get("slot") is not None)
        status = self.call("fleet_status", {})
        self.assertEqual(status["hold"], "blocked")
        self.assertEqual(status["side"], "left")
        self.assertAlmostEqual(status["distance_m"], .392, places=3)
        self.assertIn("0.40", status["hold_error"])
        with patch.object(self.manager, "_apply_manual_formation_async") as apply:
            for name, args in MOTION_CALLS:
                with self.assertRaisesRegex(ToolError, "仅可观测"):
                    self.call(name, args)
            apply.assert_not_called()
        self.assertIsNone(self.control.job)
        self.call("stop", {})
        self.wait_until(lambda: self.manager._manual_hold_state is None)
        for robot in self.manager.robots.values():
            self.assertFalse(any(topic == RTC_TOPIC["WIRELESS_CONTROLLER"]
                                 for topic, *_ in robot.conn.datachannel.pub_sub.published))

    def wait_until(self, condition, timeout=2.):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for robot in self.manager.robots.values():
                callback = robot.conn.datachannel.pub_sub.subscriptions.get(RTC_TOPIC["LIDAR_LOCALIZATION_ODOM"])
                if callback:
                    callback({"header": {"frame_id": "odom"}, "pose": {"pose": {
                        "position": {"x": getattr(self, "offsets", {}).get(robot.id, 0.), "y": 0., "z": 0.},
                        "orientation": {"x": 0., "y": 0., "z": 0., "w": 1.},
                    }}})
            self.app.processEvents()
            if condition():
                return
            time.sleep(.01)
        self.fail("backend did not reach expected state")

    def calibrate(self):
        self.call("select_pair", PAIR)
        self.manager.set_ground_alignment("b", {"b": (0., 0., 0., 0.), "a": (0., 1., 0., 0.)},
                                          dict.fromkeys("ab", "odom"))

    def start_hold(self):
        self.calibrate()
        self.call("start_hold", PAIR)
        self.wait_until(lambda: self.call("fleet_status", {})["hold"] == "ready")
        self.assertEqual(self.call("fleet_status", {})["slot"]["left_m"], 1.)

    def test_selection_change_invalidates_startup_and_emergency_stop_retires_drive(self):
        self.calibrate()
        startup = Future()
        with patch.object(self.manager, "start_manual_relative_position_hold", return_value=startup):
            self.call("start_hold", PAIR)
            self.devices._list.clearSelection()
            self.assertTrue(startup.cancelled())
            self.assertFalse(self.control.busy())
        self.start_hold()
        self.call("drive_hold", DRIVE)
        with patch.object(self.manager, "emergency_stop_go2"):
            self.panel._on_emergency_stop()
        self.assertFalse(self.control.busy())
        self.assertEqual(self.call("fleet_status", {})["hold"], "off")

    def test_failed_startup_does_not_leave_a_remote_hold(self):
        self.calibrate()
        for panel_first in (False, True):
            startup = Future()
            with patch.object(self.manager, "start_manual_relative_position_hold", return_value=startup):
                self.call("start_hold", PAIR)
                startup.set_exception(RuntimeError("private"))
                if panel_first:
                    self.panel._tick_joystick()
                status = self.call("fleet_status", {})
                self.assertFalse(self.control.busy())
                self.assertEqual(status["hold"], "off")
                self.assertEqual(status["last_task"]["status"], "failed")
                self.assertNotIn("private", json.dumps(status))

    def test_short_drive_neutralizes_then_stop_releases_lease(self):
        self.start_hold()
        for args in [dict(DRIVE, duration_ms=1000), dict(DRIVE, left_mps=.12)]:
            with self.assertRaises(ToolError):
                self.call("drive_hold", args)
        self.call("drive_hold", DRIVE)
        with self.assertRaises(ToolError):
            self.call("drive_distance", TRAVEL)
        with self.assertRaises(ToolError):
            self.call("adjust_formation", ADJUST)
        self.wait_until(lambda: not self.call("fleet_status", {})["driving"])
        packets = [v for topic, v, *_ in self.manager.robots["b"].conn.datachannel.pub_sub.published
                   if topic == RTC_TOPIC["WIRELESS_CONTROLLER"]]
        self.assertGreater(packets[0]["ly"], 0.)
        self.assertLess(packets[0]["lx"], 0.)
        self.assertEqual((packets[-1]["ly"], packets[-1]["lx"]), (0., 0.))
        self.call("stop", {})
        self.wait_until(lambda: all(self.manager.motion_status(r).owner == "idle" for r in "ab"))
        self.assertFalse(self.control.busy())

    def test_expired_timed_drive_without_submissions_is_not_a_success(self):
        from mcp_fleet import _drive
        self.start_hold()
        state = self.manager._manual_hold_state
        job = self.manager._submit(_drive(self.manager, state, (0., -.1, 0.), time.monotonic() - .1))
        with self.assertRaisesRegex(ToolError, "未向两机完整提交"):
            job.result(timeout=1)
        self.assertEqual(state["drive_packets"], {"a": 0, "b": 0})
        self.assertFalse(self._joystick("a") or self._joystick("b"))

    def test_bad_diagnostic_pose_does_not_prevent_stop_or_imply_zero_travel(self):
        self.start_hold()
        with patch("mcp_fleet.estimate_ground_pose", side_effect=ValueError("private")):
            with self.assertRaisesRegex(ToolError, "起始位姿"):
                self.call("drive_hold", DRIVE)
        self.assertIsNone(self.control.job)
        self.call("drive_hold", dict(DRIVE, duration_ms=800))
        self.wait_until(lambda: all(self._joystick(rid) for rid in "ab"))
        with patch("mcp_fleet.estimate_ground_pose", side_effect=ValueError("private")):
            self.call("stop", {})
        self.wait_until(lambda: all(self.manager.motion_status(r).owner == "idle" for r in "ab"))
        motion = self.call("fleet_status", {})["last_motion"]
        self.assertEqual(motion["status"], "cancelled")
        self.assertNotIn("private", json.dumps(motion))
        for rid, data in motion["robots"].items():
            self.assertIsNone(data["forward_m"])
            self.assertFalse(data["feedback_updated"])
            self.assertGreater(data["packets"], 0)
            self.assertFalse(any(self._joystick(rid)[-1].values()))

    def _joystick(self, rid):
        return [msg for topic, msg, *_ in self.manager.robots[rid].conn.datachannel.pub_sub.published
                if topic == RTC_TOPIC["WIRELESS_CONTROLLER"]]

    def _assert_pair_stopped(self, travel):
        for rid in ("a", "b"):
            packets = self._joystick(rid)
            self.assertTrue(any(msg["ly"] < 0 for msg in packets), (rid, packets))
            self.assertFalse(any(msg["ly"] > 0 for msg in packets), (rid, packets))
            self.assertEqual(travel["drive_packets"][rid], sum(msg["ly"] < 0 for msg in packets))
            self.assertEqual([packets[-1][axis] for axis in ("lx", "ly", "rx", "ry")], [0.] * 4)
            published = self.manager.robots[rid].conn.datachannel.pub_sub.published
            stop = next((i for i, (topic, msg, *_) in enumerate(published)
                         if topic == RTC_TOPIC["SPORT_MOD"]
                         and msg["header"]["identity"]["api_id"] == SPORT_CMD["StopMove"]), None)
            self.assertIsNotNone(stop, rid)
            self.assertFalse(any(topic == RTC_TOPIC["WIRELESS_CONTROLLER"] and any(msg.values())
                                 for topic, msg, *_ in published[stop + 1:]), rid)

    def _distance_run(self, moving_ids):
        """Simulate feedback independently of the requested distance and stick values."""
        self.start_hold()
        self.assertEqual(self.call("drive_distance", TRAVEL)["status"], "pending")
        self.offsets = dict.fromkeys("ab", 0.)
        phases = set()
        next_step = settled_at = None

        def finished():
            nonlocal next_step, settled_at
            status = self.call("fleet_status", {})
            travel = status["travel"]
            if not travel:
                return False
            phase = travel["phase"]
            phases.add(phase)
            now = time.monotonic()
            if phase in ("failed", "cancelled"):
                return not self.control.job
            if phase == "completed":
                self.assertIsNotNone(settled_at, "declared arrival while still moving")
                return self.control.job is None and now - settled_at >= .5
            self.assertNotEqual(status["hold"], "ready")
            if phase == "driving" and next_step is None:
                next_step = now + .05
            if next_step is not None and now >= next_step:
                for rid in moving_ids:
                    self.offsets[rid] = max(-.092, self.offsets[rid] - .0035)
                if settled_at is None and all(value == -.092 for value in self.offsets.values()):
                    settled_at = now
                next_step = now + .05
            return False

        self.wait_until(finished, timeout=4.)
        status = self.call("fleet_status", {})
        self.assertIn("driving", phases)
        self.assertEqual(status["travel"]["target_m"], TRAVEL["forward_m"])
        self.assertEqual(set(status["travel"]["robots"]), {"a", "b"})
        self._assert_pair_stopped(status["travel"])
        return status, phases

    def test_drive_distance_requires_ready_pair_and_bounded_signed_distance(self):
        with self.assertRaises(ToolError):
            self.call("drive_distance", TRAVEL)
        self.start_hold()
        for distance in (-.1, -.04, .04, .1):
            self.assertTrue(validate("drive_distance", dict(**PAIR, forward_m=distance)))
        for distance in (0, -.039, .039, -.101, .101, True, float("nan")):
            with self.assertRaises(ToolError):
                self.call("drive_distance", dict(**PAIR, forward_m=distance))
        with self.assertRaises(ToolError):
            self.call("drive_distance", dict(reference_id="a", follower_id="b", forward_m=-.1))
        self.assertIsNone(self.control.job)
        for rid in ("a", "b"):
            self.assertFalse(self._joystick(rid))

    def test_drive_distance_without_breakaway_never_reports_arrival(self):
        result, _ = self._distance_run(moving_ids=())
        self.assertEqual(result["travel"]["phase"], "failed")
        self.assertEqual(result["last_task"]["status"], "failed")
        for measured in result["travel"]["robots"].values():
            self.assertAlmostEqual(measured["forward_m"], 0.)

    def test_drive_distance_measures_common_motion_and_waits_for_settling(self):
        result, phases = self._distance_run(moving_ids=("a", "b"))
        self.assertIn("settling", phases)
        self.assertEqual(result["travel"]["phase"], "completed")
        self.assertEqual(result["last_task"]["status"], "ok")
        for measured in result["travel"]["robots"].values():
            self.assertAlmostEqual(measured["forward_m"], -.092, delta=.004)
            self.assertAlmostEqual(measured["left_m"], 0.)
            self.assertAlmostEqual(measured["yaw_deg"], 0.)

    def test_drive_distance_one_stalled_robot_stops_both(self):
        result, _ = self._distance_run(moving_ids=("b",))
        self.assertEqual(result["travel"]["phase"], "failed")
        self.assertEqual(result["last_task"]["status"], "failed")
        progress = result["travel"]["robots"]
        self.assertAlmostEqual(progress["a"]["forward_m"], 0.)
        self.assertTrue(-.05 < progress["b"]["forward_m"] < 0., progress)

    def test_drive_distance_cancel_neutralizes_both_and_disallows_overlap(self):
        self.start_hold()
        self.call("drive_distance", TRAVEL)
        self.wait_until(lambda: all(any(msg["ly"] < 0 for msg in self._joystick(rid)) for rid in "ab"))
        for name, args in MOTION_CALLS:
            with self.assertRaises(ToolError):
                self.call(name, args)
        self.call("stop", {})
        self.wait_until(lambda: all(self.manager.motion_status(rid).owner == "idle" for rid in "ab"))
        status = self.call("fleet_status", {})
        self.assertEqual(status["travel"]["phase"], "cancelled")
        self.assertEqual(status["hold"], "off")
        self._assert_pair_stopped(status["travel"])

    def test_drive_distance_cancel_before_motion_never_sends_a_late_command(self):
        self.start_hold()
        self.call("drive_distance", TRAVEL)
        self.assertEqual(self.call("fleet_status", {})["travel"]["phase"], "measuring")
        self.call("stop", {})
        self.wait_until(lambda: self.manager._manual_hold_state is None)
        result = self.call("fleet_status", {})["travel"]
        self.assertEqual(result["phase"], "cancelled")
        self.assertEqual(result["drive_packets"], {"a": 0, "b": 0})
        self.assertFalse(any(any(msg.values()) for rid in "ab" for msg in self._joystick(rid)))

    def test_formation_bounds_and_manual_takeover(self):
        self.start_hold()
        for delta in (dict(forward_m=.2), dict(yaw_deg=11), dict(left_m=.39)):
            with self.assertRaises(ToolError):
                self.call("adjust_formation", {**ADJUST, **delta})
        self.call("adjust_formation", ADJUST)
        self.wait_until(lambda: self.manager._manual_hold_state["formation_spec"] is not None)
        self.assertFalse(self.manager._manual_hold_state["formation_spec"]["disable_avoidance"])
        self.panel._stop_manual_hold_or_formation()
        self.call("stop", {})
        self.assertTrue(self.panel._manual_hold_check.isChecked())
        self.assertEqual(self.call("fleet_status", {})["hold"], "local")
        with self.assertRaises(ToolError):
            self.call("drive_hold", DRIVE)
        self.panel._manual_hold_check.setChecked(False)
