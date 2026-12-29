"""Exercise real control widgets + backend with fake transports and synthetic odometry."""
import json
import os
import time
import unittest
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt6.QtWidgets import QApplication, QWidget
from test_relative_position_backend import _FakeRobot
from unitree_webrtc_connect.constants import RTC_TOPIC

from backend import (
    ROBOT_TYPE_G1,
    ROBOT_TYPE_GO2,
    STATUS_CONNECTED,
    RobotInfo,
    RobotManager,
)
from fleet_mcp import ToolError
from lidar_mapping import PlanarPosePreview
from main_window import ControlPanel, LogPanel, RobotListPanel
from mcp_fleet import FleetControl

PAIR = dict(reference_id="b", follower_id="a")
DRIVE = dict(**PAIR, forward_mps=.08, left_mps=.06, duration_ms=200)
ADJUST = dict(**PAIR, forward_m=0., left_m=1.1, yaw_deg=0.)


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

    def test_calibration_requires_two_consistent_reciprocal_windows(self):
        self.call("select_pair", PAIR)

        async def attach(rid, callback):
            callback(np.array([[0., 0., .1], [.2, 0., .1]]),
                     SimpleNamespace(frame_id="odom", robot_center=(0., 0., .3), pose=None,
                                     captured_monotonic=None, connection=self.manager.robots[rid].conn))

        fit = PlanarPosePreview(((0., 1., 0., 0.),), reciprocal=True)
        other = PlanarPosePreview(((0., 1.05, 0., 0.),), reciprocal=True)
        with (patch.multiple("mcp_fleet", _AUTO_CORRECTION_MIN_FRAMES=1,
                             _AUTO_CORRECTION_MIN_POINTS=1),
              patch.object(self.manager, "_attach_lidar_preview", side_effect=attach),
              patch.object(self.manager, "_detach_lidar_preview") as detach,
              patch("mcp_fleet.estimate_planar_preview", side_effect=[fit, other, fit, fit])):
            for expected in ("failed", "ok"):
                self.call("calibrate_pair", PAIR)
                self.wait_until(lambda: not self.control.job or self.control.job.done())
                status = self.call("fleet_status", {})
                self.assertEqual(status["last_task"]["status"], expected)
                self.assertEqual(status["calibrated"], expected == "ok")
            self.assertEqual(detach.call_count, 8)
        self.assertEqual(self.manager.ground_alignment[0], "b")
        self.assertFalse(self.panel._manual_hold_check.isChecked())

    def wait_until(self, condition):
        deadline = time.monotonic() + 2.
        while time.monotonic() < deadline:
            for robot in self.manager.robots.values():
                callback = robot.conn.datachannel.pub_sub.subscriptions.get(RTC_TOPIC["LIDAR_LOCALIZATION_ODOM"])
                if callback:
                    callback({"header": {"frame_id": "odom"}, "pose": {"pose": {
                        "position": {"x": 0., "y": 0., "z": 0.},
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

    def test_formation_bounds_and_manual_takeover(self):
        self.start_hold()
        for delta in (dict(forward_m=.2), dict(yaw_deg=11), dict(left_m=.79)):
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
