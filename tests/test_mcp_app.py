"""Application side of MCP: real UI, isolated files, no live robot transport."""
import json
import logging
import os
import tempfile
import time
import unittest
from concurrent.futures import Future, ThreadPoolExecutor
from functools import partial
from pathlib import Path
from unittest.mock import AsyncMock, Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtTest import QTest
from PyQt6.QtWidgets import (
    QAbstractButton,
    QApplication,
    QComboBox,
    QMessageBox,
    QPushButton,
    QTextEdit,
)
from test_relative_position_backend import _FakeRobot

import fleet_mcp
from backend import RTC_TOPIC, SPORT_CMD, STATUS_CONNECTED, ConfigManager, RobotInfo, _NoiseFilter
from choreography import ChoreoEditorDialog, ChoreoLibraryDialog, ChoreoScript
from dialogs import PresetEditorDialog
from fleet_mcp import ToolError
from go2_avoidance import AvoidanceState
from main_window import ConfigPickerDialog, MainWindow, SaveConfigDialog
from mcp_bridge import LocalBridge
from mcp_dance import DanceLibrary
from mcp_settings import MCPSettingsDialog


class AppTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.directory = Path(tmp.name)
        self.path = str(self.directory / "config.json")
        self.config = ConfigManager(self.path)
        with (patch("main_window.ConfigManager", return_value=self.config),
              patch("mcp_controller.LocalBridge", partial(LocalBridge, directory=self.directory, port=0)),
              patch("mcp_controller.DanceLibrary", partial(DanceLibrary, self.directory))):
            self.window = MainWindow()
        self.mcp = self.window._mcp
        self.call = self.mcp.dispatch
        self.manager = self.window._manager
        self.addCleanup(self.manager._thread.join, 3)
        self.addCleanup(self.window.deleteLater)
        self.addCleanup(self.window.close)
        for i, rid in enumerate(("a", "b"), 1):
            robot = RobotInfo(rid, rid.upper(), "go2", ip=f"192.168.40.{i}",
                              sn=f"TEST{i}", token="hidden-token", aes_128_key="hidden-key")
            robot.status, robot.conn = STATUS_CONNECTED, _FakeRobot(rid)
            self.manager.robots[rid] = robot
            self.manager.robot_added.emit(rid)
        self.send = self.manager.send_sport_cmd_fire_and_forget = Mock()
        self.stop = self.manager.stop_choreography = Mock()
        self.program = {"name": "问候", "tracks": [
            {"robot_type": "go2", "steps": [{"action": "Hello"}]},
            {"robot_type": "go2", "steps": [{"action": "wait", "duration_ms": 150},
                                            {"action": "Dance1"}]}]}
        self.play = {"filename": "问候.json", "robot_ids": ["a", "b"]}

    def start_client(self):
        self.mcp.bridge.start(allow_control=True)
        self.mcp.initialize()

    def test_avoidance_permission_requires_control_and_cannot_be_granted_remotely(self):
        self.mcp.bridge.start(allow_unverified_avoidance=True)
        self.mcp.initialize()
        self.assertIs(self.mcp.bridge.allow_unverified_avoidance, False)
        self.assertIs(self.call("fleet_status", {})["allow_unverified_avoidance"], False)
        self.mcp.shutdown()
        self.start_client()
        for name, args in (("fleet_status", {}), ("set_avoidance", {}),
                           ("start_hold", {"reference_id": "a", "follower_id": "b"})):
            with self.assertRaisesRegex(ToolError, "参数无效"):
                self.call(name, dict(args, allow_unverified_avoidance=True))
        self.assertIs(self.call("fleet_status", {})["allow_unverified_avoidance"], False)
        self.send.assert_not_called()

    def test_local_avoidance_permission_is_for_one_start_and_not_saved(self):
        self.window._mcp_btn.click()
        settings = self.window.findChild(MCPSettingsDialog)
        self.addCleanup(settings.close)
        choice = settings._allow_unverified_avoidance
        self.assertFalse(choice.isEnabled())
        self.assertFalse(choice.isChecked())
        settings._control.click()
        self.assertTrue(choice.isEnabled())
        choice.click()
        self.assertIn("现场看护", settings._warning.text())
        settings._control.click()
        self.assertFalse(choice.isEnabled())
        self.assertFalse(choice.isChecked())
        settings._control.click()
        choice.click()
        with (patch.object(self.manager, "set_avoidance") as configure,
              self.assertLogs("unitree.mcp", level="INFO") as events):
            settings._apply.click()
            self.assertIs(self.mcp.bridge.allow_unverified_avoidance, True)
            self.assertFalse(choice.isChecked())
            self.assertIn("下次启动", choice.text())
            self.assertIn("当前服务允许", settings._avoidance_status.text())
            self.assertIn("现场看护", settings._warning.text())
            for filename in ("mcp-settings.json", "mcp-local.json"):
                saved = json.loads((self.directory / filename).read_text("utf-8"))
                self.assertNotIn("allow_unverified_avoidance", saved)
                self.assertNotIn("allow_control", saved)
            settings._apply.click()
            self.assertTrue(self.mcp.bridge.allow_control)
            self.assertIs(self.mcp.bridge.allow_unverified_avoidance, False)
            self.assertIn("当前服务未授权", settings._avoidance_status.text())
            configure.assert_not_called()
        text = "\n".join(events.output)
        self.assertIn("本次允许避障关闭或未知时双机移动", text)
        self.assertIn("现场看护", text)
        self.assertIn("未授权避障关闭或未知时双机移动", text)
        self.assertNotIn(self.mcp.bridge.token, text)

    def test_status_and_background_permission_revoke_on_takeover_and_estop(self):
        with ThreadPoolExecutor(1) as pool:
            def allowed():
                return pool.submit(self.mcp.fleet._allow_unverified_avoidance).result(timeout=1)

            for action in (self.window._mcp_takeover, self.window._mcp_estop):
                self.mcp.bridge.start(allow_control=True, allow_unverified_avoidance=True)
                self.mcp.initialize()
                self.assertIs(self.call("fleet_status", {})["allow_unverified_avoidance"], True)
                self.assertIs(allowed(), True)
                action.click()
                self.assertIs(allowed(), False)
                self.assertIs(self.mcp.bridge.allow_unverified_avoidance, False)
                self.assertFalse(self.mcp.bridge.is_listening())

    def test_avoidance_permission_is_cleared_on_failed_start(self):
        settings = MCPSettingsDialog(self.mcp.bridge, self.mcp.shutdown)
        self.addCleanup(settings.close)
        for key in ("allow_control", "allow_unverified_avoidance"):
            with self.assertRaises(ToolError):
                self.mcp.bridge.start(**{key: "false"})
        settings._control.click()
        settings._allow_unverified_avoidance.click()
        with (patch("mcp_bridge._Server", side_effect=OSError("unavailable")),
              patch("mcp_settings.QMessageBox.warning") as warning):
            settings._apply.click()
            warning.assert_called_once()
        self.assertFalse(settings._allow_unverified_avoidance.isChecked())
        self.assertFalse(self.mcp.bridge.is_listening())
        self.assertIs(self.mcp.bridge.allow_unverified_avoidance, False)
        settings._control.setChecked(True)
        settings._apply.click()
        self.assertTrue(self.mcp.bridge.is_listening())
        self.assertIs(self.mcp.bridge.allow_unverified_avoidance, False)

    def test_manual_stick_summary_requires_control_and_current_connection(self):
        robot = self.manager.get_robot("a")
        pub = robot.conn.datachannel.pub_sub
        for lx in (-.18, -.23, 0.):
            ticket = self.manager._motion.capture("a", robot.conn, joystick=True)
            self.manager._submit(self.manager._send_joystick_async(
                ["a"], lx, 0., 0., 0., tickets={"a": ticket})).result(timeout=1)
        count = len(pub.published)
        self.mcp.bridge.start(allow_control=False)
        self.mcp.initialize()
        self.assertNotIn("last_manual_stick", self.call("fleet_status", {})["robots"][0])
        self.mcp.shutdown()
        self.start_client()
        status = self.call("fleet_status", {})
        self.assertEqual(status["robots"][0]["last_manual_stick"]["peak"]["lx"], -.23)
        self.assertNotIn("last_manual_stick", status["robots"][1])
        self.assertEqual(len(pub.published), count)
        robot.conn = _FakeRobot("a")
        self.assertNotIn("last_manual_stick", self.call("fleet_status", {})["robots"][0])

    def test_status_timeout_is_replaced_and_stops_when_window_closes(self):
        self.start_client()
        self.manager.robot_status_changed.emit("a", STATUS_CONNECTED, "")
        timer = self.window._message_timer
        self.assertTrue(timer.isActive())
        self.assertIs(timer.parent(), self.window)
        self.manager._set_error("a", "lost")
        self.assertEqual(timer.interval(), 6000)
        self.manager.command_result.emit("b", True, "")
        self.assertEqual(timer.interval(), 3000)
        self.assertIn("B", self.window._sb_cmd_lbl.text())
        self.window.close()
        self.assertFalse(timer.isActive())

    def test_file_log_excludes_signalling_payloads_even_during_playback(self):
        def accepted(message):
            return _NoiseFilter().filter(logging.makeLogRecord({"msg": message}))

        for verbose in (False, True):
            with patch.object(_NoiseFilter, "_VERBOSE", verbose):
                self.assertFalse(accepted("Received SDP: sample"))
                self.assertFalse(accepted("con_ing_12345 response: sample"))
                self.assertFalse(accepted("con_notify response: sample"))
                self.assertTrue(accepted("Data channel opened"))
                self.assertTrue(accepted("队形停车复核未通过"))

    def test_activity_reaches_locked_and_manual_logs_and_file_logger(self):
        self.window.show()
        manual = self.window._log_panel._log_edit
        monitor = self.window._mcp_monitor.findChild(QTextEdit)
        with self.assertLogs("unitree.mcp", level="INFO") as captured:
            self.start_client()
            self.call("dance_preview", self.program)
            self.call("dance_save", self.program)
            self.call("dance_save", self.program)
            self.call("dance_play", self.play)
            self.mcp.player._tick()
            self.mcp.player._start_t -= 21
            self.mcp.player._tick()
            self.assertTrue(monitor.isVisible())
            lines = monitor.toPlainText()
            self.assertEqual(lines, manual.toPlainText())
            self.assertNotIn("[用户操作] 编排", lines)
            self.window._mcp_takeover.click()
        self.assertTrue(manual.isVisible())
        self.assertIn("[MCP] 服务已关闭", manual.toPlainText())
        self.assertEqual(lines.count("[MCP] dance_save"), 2)
        for record in captured.records:
            self.assertIn(record.getMessage(), manual.toPlainText())
        for marker in ("[MCP] initialize", "dance_preview · 预览通过", "已保存 问候.json",
                       "已覆盖 问候.json", "开始播放", "轨道 #1 · A · 打招呼",
                       "轨道 #2 · B · 等待", "dance_play · 时间线完成"):
            self.assertIn(marker, lines)
        self.assertNotIn('"tracks"', lines)

    def test_status_logs_coalesce_only_unchanged_polls(self):
        self.start_client()
        view = self.window._log_panel._log_edit
        with patch("mcp_activity.monotonic", return_value=100.) as now:
            for _ in range(12):
                self.call("fleet_status", {})
                self.call("dance_status", {})
            self.assertEqual(view.toPlainText().count("[MCP] fleet_status"), 1)
            self.assertEqual(view.toPlainText().count("[MCP] dance_status"), 1)
            self.manager._set_error("b", "offline")
            self.call("fleet_status", {})
            self.assertIn("已连接 1/2", view.toPlainText())
            self.assertEqual(view.toPlainText().count("[MCP] fleet_status"), 2)
            now.return_value = 131.
            self.call("dance_status", {})
            self.assertEqual(view.toPlainText().count("[MCP] dance_status"), 2)

    def test_async_operations_report_completion_failure_and_cancellation_without_polling(self):
        self.start_client()
        pair = {"reference_id": "a", "follower_id": "b"}
        self.call("select_pair", pair)
        fleet = self.mcp.fleet
        report = dict(slot=dict(forward_m=0., left_m=1., yaw_deg=3.),
                      position_delta_m=.01, yaw_delta_deg=.2)
        result = (dict.fromkeys("ab", (0., 0., 0., 0.)), dict.fromkeys("ab", "odom"), report)
        with patch("mcp_fleet._calibrate", return_value=result):
            self.call("calibrate_pair", pair)
            fleet.job.result(timeout=2)
            fleet._poll()
        failed = Future()
        failed.set_exception(ToolError("缺少位姿反馈"))
        fleet._watch("start_hold", failed)
        fleet._poll()
        fleet._watch("drive_hold", Future())
        self.call("stop", {})
        lines = self.window._log_panel._log_edit.toPlainText()
        self.assertIn("双机校准已提交 · 基准 A / 跟随 B", lines)
        self.assertIn("双机校准完成", lines)
        self.assertIn("两轮差 1.0 cm", lines)
        self.assertIn("start_hold 失败 · 缺少位姿反馈", lines)
        self.assertIn("drive_hold · 限时平移已取消", lines)
        self.assertIn("stop · 已请求停止", lines)

    def test_log_summaries_escape_markup_and_omit_credentials_and_private_exceptions(self):
        self.start_client()
        token = self.mcp.bridge.token
        with self.assertLogs("unitree.mcp", level="INFO") as captured:
            self.call("save_preset", {"name_in_app": "<b>组合</b>&" + token, "robot_ids": ["a"]})
            with self.assertRaises(ToolError):
                self.call("private-tool", {"access_token": "private-arg"})
            with self.assertRaises(ToolError):
                self.call("dance_play", self.play)
            with patch.object(self.mcp.library, "dispatch", side_effect=RuntimeError("private-exception")):
                with self.assertRaises(RuntimeError):
                    self.call("dance_list", {})
        lines = self.window._log_panel._log_edit.toPlainText()
        self.assertIn("<b>组合</b>&***", lines)
        self.assertIn("dance_play 失败", lines)
        self.assertIn("dance_list 失败", lines)
        for secret in (token, "private-", "hidden-token", "hidden-key", "TEST1", "192.168.40.1"):
            self.assertNotIn(secret, lines + str(captured.output))

    def test_reporting_error_does_not_change_an_accepted_result(self):
        self.start_client()
        with (patch.object(self.mcp.activity, "_devices", side_effect=RuntimeError("private-failure")),
              self.assertLogs("unitree.mcp", level="ERROR") as logged):
            self.call("dance_save", self.program)
            self.assertEqual(self.call("dance_play", self.play)["state"], "playing")
        self.assertNotIn("private-failure", str(logged.output))
        self.assertTrue(self.mcp.player._timer.isActive())

    def test_only_takeover_and_emergency_remain_after_client_initialize(self):
        self.window.show()
        self.window._mcp_btn.click()
        settings = self.window.findChild(MCPSettingsDialog)
        settings._control.setChecked(True)
        settings._apply.click()
        self.assertTrue(self.window._workspace.isEnabled())
        self.assertTrue(settings.isVisible())
        with patch.object(fleet_mcp, "DIRECTORY", self.directory), ThreadPoolExecutor(1) as pool:
            future = pool.submit(fleet_mcp.local_initialize, {
                "protocolVersion": fleet_mcp.VERSIONS[0], "capabilities": {},
                "clientInfo": {"name": "test", "version": "1"}})
            while not future.done():
                self.app.processEvents()
                time.sleep(.005)
            future.result()
        self.assertFalse(settings.isVisible())
        self.assertFalse(self.window._workspace.isEnabled())
        self.assertFalse(self.window._mcp_btn.isEnabled())
        self.assertEqual({b for b in self.window.findChildren(QAbstractButton) if b.isVisible()},
                         {self.window._mcp_takeover, self.window._mcp_estop})
        args = {"reference_id": "a", "follower_id": "b"}
        self.call("select_pair", args)
        self.assertEqual(self.call("fleet_status", {})["selected_ids"], ["a", "b"])
        self.assertTrue(self.window._control_panel._joystick_timer.isActive())
        with patch.object(self.manager, "begin_manual_gesture") as gesture:
            QTest.keyClick(self.window, Qt.Key.Key_W)
            self.window._control_panel.get_active_panel()._btn_fwd.click()
            gesture.assert_not_called()
        self.call("dance_save", self.program)
        self.call("dance_play", self.play)
        self.assertFalse(self.mcp.player.isVisible())
        self.assertTrue(self.mcp.player._timer.isActive())
        self.assertIn(self.play["filename"], self.window._mcp_activity.text())
        self.assertTrue(self.window._mcp_progress.isVisible())
        self.assertEqual(self.window._mcp_robots.item(0, 4).text(), "编排播放")
        self.manager.robots["a"].battery = 78
        self.window._refresh_statusbar()
        self.assertEqual(self.window._mcp_robots.item(0, 3).text(), "78%")
        self.mcp.initialize()  # another client cannot restart the timeline
        self.assertTrue(self.mcp.player._timer.isActive())
        self.window._mcp_takeover.click()
        self.assertTrue(self.window._workspace.isEnabled())
        self.assertTrue(self.window._workspace.isVisible())
        self.assertFalse(self.window._mcp_monitor.isVisible())
        self.assertFalse(self.window._mcp_bar.isVisible())
        self.assertFalse(self.mcp.bridge.is_listening())
        self.assertListEqual(list(self.manager.robots), ["a", "b"])
        with self.assertRaises(ToolError):
            self.call("dance_play", self.play)
        with patch.object(self.manager, "begin_manual_gesture", return_value={}) as gesture:
            QTest.keyClick(self.window, Qt.Key.Key_W)
            gesture.assert_called_once_with(["a", "b"])

    def test_busy_local_action_refuses_handshake_without_stealing_control(self):
        self.mcp.bridge.start(allow_control=True)
        lease = self.manager.begin_choreography_control(["a"])
        with self.assertRaises(ToolError):
            self.mcp.initialize()
        self.assertTrue(self.window._workspace.isEnabled())
        self.assertIs(self.manager._playback_lease, lease)
        self.manager.end_choreography_control(lease)
        self.mcp.initialize()
        self.assertTrue(self.mcp.frozen)

    def test_handshake_distinguishes_local_hold_from_open_mapping_window(self):
        self.mcp.bridge.start(allow_control=True)
        panel = self.window._control_panel
        with patch.object(panel._manual_hold_check, "isChecked", return_value=True):
            with self.assertRaisesRegex(ToolError, "取消保持"):
                self.mcp.initialize()
        self.assertFalse(self.mcp.frozen)
        with patch.object(panel, "_mapping_dialog", Mock(isVisible=Mock(return_value=True))):
            with self.assertRaisesRegex(ToolError, "点云窗口"):
                self.mcp.initialize()
        self.assertFalse(self.mcp.frozen)
        self.mcp.initialize()
        self.assertTrue(self.mcp.frozen)

    def test_frozen_controls_allow_remote_hold_and_takeover_releases_it(self):
        self.window.show()
        self.start_client()
        self.manager.avoidance_state = Mock(return_value=AvoidanceState(status="verified", actual=True))
        pair = {"reference_id": "a", "follower_id": "b"}
        self.call("select_pair", pair)
        self.manager.set_ground_alignment("a", {"a": (0., 0., 0., 0.), "b": (0., 1., 0., 0.)},
                                          {"a": "odom", "b": "odom"})
        self.call("start_hold", pair)
        end = time.monotonic() + 2
        while time.monotonic() < end:
            for r in self.manager.robots.values():
                callback = r.conn.datachannel.pub_sub.subscriptions.get(RTC_TOPIC["LIDAR_LOCALIZATION_ODOM"])
                if callback:
                    callback({"header": {"frame_id": "odom"}, "pose": {"pose": {
                        "position": {"x": 0., "y": 0., "z": 0.},
                        "orientation": {"x": 0., "y": 0., "z": 0., "w": 1.}}}})
            self.app.processEvents()
            if self.call("fleet_status", {})["hold"] == "ready":
                break
            time.sleep(.01)
        else:
            self.fail("MCP hold did not become ready while the GUI was locked")
        self.assertTrue(self.mcp.frozen)
        self.window._mcp_takeover.click()
        self.assertFalse(self.mcp.fleet.busy())
        self.assertFalse(self.window._control_panel._manual_hold_check.isChecked())
        end = time.monotonic() + 1
        while self.manager._manual_hold_state and time.monotonic() < end:
            time.sleep(.01)
        self.assertIsNone(self.manager._manual_hold_state)

    def test_live_battery_is_shared_between_the_list_and_the_locked_monitor(self):
        self.start_client()
        robot = self.manager.robots["a"]
        self.manager._submit(self.manager._setup_go2_monitoring("a")).result(timeout=1)
        callback = robot.conn.datachannel.pub_sub.subscriptions[RTC_TOPIC["LOW_STATE"]]
        row = self.window._list_panel._widget_map["a"]
        for value in (84, 0):
            callback({"data": {"bms_state": {"soc": value}}})
            self.window._refresh_statusbar()
            item = self.window._mcp_robots.item(0, 3)
            self.assertFalse(item.icon().isNull())
            self.assertEqual(item.text(), f"{value}%")
            self.assertEqual(row._bat_lbl.text(), item.text())
            self.assertEqual(self.call("fleet_status", {})["robots"][0]["battery"], value)
        self.manager._set_error("a", "disconnected")
        callback({"data": {"bms_state": {"soc": 90}}})
        self.window._refresh_statusbar()
        self.assertEqual(self.window._mcp_robots.item(0, 3).text(), "—")
        self.window._mcp_takeover.click()
        self.assertEqual(row._bat_lbl.text(), "—")

    def test_estop_interrupts_timeline_and_stops_unselected_robots_without_recovery(self):
        self.start_client()
        del self.manager.stop_choreography
        for robot in self.manager.robots.values():
            robot.conn.datachannel.pub_sub.publish_request_new = AsyncMock()
            robot.conn.disconnect = AsyncMock()
        self.assertEqual(self.call("fleet_status", {})["selected_ids"], [])
        self.call("dance_save", self.program)
        self.call("dance_play", self.play)
        self.window._mcp_estop.click()
        self.assertIsNone(self.mcp.player)
        self.assertEqual(self.mcp._dance_status()["state"], "interrupted")
        self.assertIsNone(self.manager._playback_lease)
        self.assertFalse(self.mcp.bridge.is_listening())
        self.assertTrue(self.mcp.frozen)
        self.assertFalse(self.window._workspace.isEnabled())
        self.window._mcp_takeover.click()
        self.assertFalse(self.mcp.frozen)
        self.window.close()
        for robot in self.manager.robots.values():
            pub = robot.conn.datachannel.pub_sub
            self.assertEqual([c.args for c in pub.publish_request_new.await_args_list], [
                (RTC_TOPIC["SPORT_MOD"], {"api_id": SPORT_CMD["StopMove"], "priority": 1}),
                (RTC_TOPIC["SPORT_MOD"], {"api_id": SPORT_CMD["Damp"], "priority": 1})])
            self.assertEqual([topic for topic, *_ in pub.published], [RTC_TOPIC["WIRELESS_CONTROLLER"]])

    def test_space_stops_without_selection_even_when_takeover_has_focus(self):
        self.window.show()
        self.start_client()
        self.window.activateWindow()
        self.window._mcp_takeover.setFocus()
        self.app.processEvents()
        with patch.object(self.manager, "emergency_stop_all_go2") as estop:
            QTest.keyClick(self.window._mcp_takeover, Qt.Key.Key_Space)
            estop.assert_called_once_with()
        self.assertTrue(self.mcp.emergency)
        self.assertFalse(self.mcp.bridge.is_listening())

    def test_estop_clears_wait_only_playback_without_motion_lease(self):
        self.start_client()
        for track in self.program["tracks"]:
            track["steps"] = [{"action": "wait", "duration_ms": 500}]
        self.call("dance_save", self.program)
        self.call("dance_play", self.play)
        self.assertIsNone(self.manager._playback_lease)
        with patch.object(self.manager, "emergency_stop_all_go2"):
            self.window._mcp_estop.click()
        self.assertIsNone(self.mcp.player)
        self.stop.assert_not_called()

    def test_g1_confirmation_follows_go2_stop_and_disallows_replaced_connection(self):
        robot = self.manager.robots["b"]
        robot.robot_type = "g1"
        for confirm, replace in [(False, False), (True, True), (True, False)]:
            self.start_client()
            observations = []
            def prompt(*args):
                observations.append((go2.called, self.mcp.bridge.is_listening(), self.mcp.frozen))
                if replace:
                    robot.conn = _FakeRobot("b")
                return QMessageBox.StandardButton.Yes if confirm else QMessageBox.StandardButton.No
            with (patch.object(self.manager, "emergency_stop_all_go2") as go2,
                  patch.object(self.manager, "emergency_stop_g1") as g1,
                  patch("main_window.QMessageBox.warning", side_effect=prompt)):
                self.window._mcp_estop.click()
                self.assertEqual(observations, [(True, False, True)])
                if confirm and not replace:
                    g1.assert_called_once_with(["b"])
                else:
                    g1.assert_not_called()
                self.assertTrue(self.mcp.frozen)
                self.window._mcp_takeover.click()

    def test_mixed_estop_retires_delayed_work_before_g1_confirmation(self):
        self.start_client()
        self.manager.robots["b"].robot_type = "g1"
        self.program["tracks"][1] = {"robot_type": "g1", "steps": [{"action": "鼓掌"}]}
        self.call("dance_save", self.program)
        self.call("dance_play", self.play)
        player = self.mcp.player
        delayed = []
        with patch("choreography.QTimer.singleShot", side_effect=lambda _, fn: delayed.append(fn)):
            player._schedule_sport_cmd("a", player._script.tracks[0].steps[0], 300)
        self.send.reset_mock()
        observed = []

        def confirm(*args):
            observed.append((player._timer.isActive(), self.manager._playback_lease,
                             self.mcp.bridge.is_listening(), self.mcp.player))
            delayed[0]()
            return QMessageBox.StandardButton.No

        with (patch.object(self.manager, "emergency_stop_all_go2"),
              patch.object(self.manager, "emergency_stop_g1") as damp,
              patch("main_window.QMessageBox.warning", side_effect=confirm)):
            self.window._mcp_estop.click()
            damp.assert_not_called()
        self.assertEqual(observed, [(False, None, False, None)])
        self.send.assert_not_called()
        self.stop.assert_not_called()
        self.window.close()
        self.assertEqual([payload["ly"] for topic, payload, *_ in
                          self.manager.robots["b"].conn.datachannel.pub_sub.published
                          if topic == RTC_TOPIC["WIRELESS_CONTROLLER"]], [0.])

    def test_authoring_without_motion_and_takeover_before_reconfiguration(self):
        self.assertFalse(self.mcp.bridge.is_listening())
        self.window._mcp_btn.click()
        settings = self.window.findChild(MCPSettingsDialog)
        self.addCleanup(settings.close)
        settings._apply.click()
        self.assertTrue(self.mcp.bridge.token)
        self.assertTrue(settings.isVisible())
        self.assertTrue(settings._copy_token.isEnabled())
        self.assertFalse(self.mcp.frozen)
        with self.assertRaisesRegex(ToolError, "initialize"):
            self.call("fleet_status", {})
        self.assertFalse(self.mcp.frozen)
        self.mcp.initialize()
        self.assertFalse(settings.isVisible())
        self.assertFalse(settings._apply.isEnabled())
        self.assertTrue(self.call("fleet_status", {})["gui_frozen"])
        self.assertFalse(self.call("fleet_status", {})["allow_control"])
        self.call("dance_save", self.program)
        self.assertTrue(ChoreoScript.load(str(self.directory / "问候.json")).has_any_steps())
        for name, args in [("dance_play", self.play), ("connect_preset", {"name_in_app": "X"}),
                           ("save_preset", {"name_in_app": "X", "robot_ids": ["a"]})]:
            with self.assertRaisesRegex(ToolError, "允许"):
                self.call(name, args)
        self.send.assert_not_called()
        self.window._mcp_takeover.click()
        self.assertFalse(self.mcp.bridge.is_listening())
        self.window._mcp_btn.click()
        self.assertTrue(settings.isVisible())
        settings._auth.setChecked(False)
        settings._control.setChecked(True)
        settings._apply.click()
        self.assertFalse(self.mcp.bridge.token)
        self.mcp.initialize()
        self.assertTrue(self.call("fleet_status", {})["allow_control"])
        self.assertEqual(self.call("dance_play", self.play)["state"], "playing")
        self.mcp.player._tick()
        self.assertEqual(self.send.call_args.args[:2], (["a"], SPORT_CMD["Hello"]))
        self.assertEqual(self.manager.motion_status("b").owner, "choreography")
        self.window._mcp_takeover.click()
        self.assertFalse(self.mcp.frozen)
        self.assertFalse(self.mcp.bridge.allow_control)
        self.assertEqual(self.mcp._dance_status()["state"], "stopped")
        self.stop.assert_called_once_with(["a", "b"])
        self.assertIsNone(self.manager._playback_lease)
        self.assertIsNone(self.mcp.player)
        self.assertFalse((self.directory / "mcp-local.json").exists())

    def test_local_adapter_round_trip_of_example_across_listener_change(self):
        example = Path(__file__).resolve().parents[1] / "examples" / "双机呼应.json"
        expected = json.loads(example.read_text("utf-8"))
        with patch.object(fleet_mcp, "DIRECTORY", self.directory), ThreadPoolExecutor(1) as pool:
            def remote(tool, arguments):
                result = pool.submit(fleet_mcp.local_call, tool, arguments)
                while not result.done():
                    self.app.processEvents()
                    time.sleep(.005)
                return result.result()

            self.mcp.bridge.start()
            saved = remote("dance_save", expected["mcp_program"])
            self.assertEqual(saved["duration_ms"], 12000)
            self.mcp.shutdown()
            self.mcp.bridge.start(require_token=False)
            read = remote("dance_read", {"filename": saved["filename"]})
            self.assertEqual(read["program"], expected.pop("mcp_program"))
            self.assertEqual(read["script"], expected)
            with self.assertRaises(ToolError):
                remote("dance_play", {"filename": saved["filename"], "robot_ids": ["a", "b"]})
            self.send.assert_not_called()

    def test_play_rechecks_layout_connection_and_lease(self):
        self.start_client()
        self.call("dance_save", self.program)
        for ids in (["a"], ["b", "a"], ["a", "a"]):
            with self.assertRaises(ToolError):
                self.call("dance_play", dict(self.play, robot_ids=ids))
        b = self.manager.robots["b"]
        for key, bad_value in [("status", "disconnected"), ("conn", None),
                               ("robot_type", "g1"), ("ip", "192.168.40.1")]:
            with patch.object(b, key, bad_value), self.assertRaises(ToolError):
                self.call("dance_play", self.play)
        lease = self.manager.begin_choreography_control(["a"])
        with self.assertRaises(ToolError):
            self.call("dance_play", self.play)
        self.call("stop", {})
        self.assertIs(self.manager._playback_lease, lease)
        self.manager.end_choreography_control(lease)
        self.send.assert_not_called()
        native = self.call("dance_read", {"filename": "问候.json"})["script"]
        native["tracks"][0]["steps"][0]["api_id"] = SPORT_CMD["FrontFlip"]
        (self.directory / "问候.json").write_text(json.dumps(native), "utf-8")
        with self.assertRaises(ToolError):
            self.call("dance_play", self.play)
        self.send.assert_not_called()

    def test_round_trip_via_desktop_library_and_editor(self):
        self.mcp.bridge.start()
        self.mcp.initialize()
        self.call("dance_save", self.program)
        with patch("choreography.CHOREO_AUTO_DIR", str(self.directory)):
            library = ChoreoLibraryDialog(self.manager,
                                          get_ordered_robots=self.window._list_panel.get_ordered_robot_infos)
        self.addCleanup(library.close)
        script = next(s for s in library._scripts if s and s.name == self.program["name"])
        editor = ChoreoEditorDialog(self.manager, initial_script=script)
        self.addCleanup(editor.close)
        self.assertEqual(len(editor._script.relative_position["ground_markers"]), 2)
        editor._script.tracks[1].steps[0].duration_ms = 800
        path = self.directory / self.play["filename"]
        editor._script.save(str(path))
        updated = self.call("dance_read", {"filename": path.name})
        self.assertEqual(updated["program"]["tracks"][1]["steps"][0]["duration_ms"], 800)
        self.assertTrue(self.call("dance_save", updated["program"])["overwritten"])
        for change in ({"enabled": True}, {"ground_markers": [{"x_m": 1}]}):
            editor._script.relative_position.update(enabled=False)
            editor._script.relative_position.update(change)
            editor._script.save(str(path))
            with self.assertRaises(ToolError):
                self.call("dance_save", self.program)
        self.send.assert_not_called()

    def test_running_script_is_a_snapshot_and_cannot_be_started_twice(self):
        self.start_client()
        self.call("dance_save", self.program)
        self.call("dance_play", self.play)
        with self.assertRaises(ToolError):
            self.call("dance_play", self.play)
        self.program["tracks"][0]["steps"][0]["action"] = "Dance2"
        self.assertTrue(self.call("dance_save", self.program)["overwritten"])
        self.mcp.player._tick()
        self.assertEqual(self.send.call_args.args[1], SPORT_CMD["Hello"])
        self.mcp.player._start_t -= 21
        self.mcp.player._tick()
        result = self.call("fleet_status", {})["dance"]
        self.assertEqual(result["state"], "completed")
        self.assertEqual(result["elapsed_ms"], 20150)
        self.assertIsNone(self.mcp.player)
        self.call("dance_play", self.play)
        self.call("stop", {})
        self.assertTrue(self.mcp.frozen)
        self.assertEqual(self.call("dance_status", {})["state"], "stopped")

    def test_local_takeover_and_service_shutdown_retire_only_owned_playback(self):
        self.start_client()
        self.call("dance_save", self.program)
        self.call("dance_play", self.play)
        with patch.object(self.manager, "_submit_motion_stop"):
            self.manager.begin_manual_gesture(["a"])
        self.assertEqual(self.call("dance_status", {})["state"], "interrupted")
        self.assertIsNone(self.mcp.player)
        self.stop.assert_not_called()
        self.call("dance_play", self.play)
        self.window.close()
        self.assertFalse(self.mcp.bridge.is_listening())
        self.assertIsNone(self.mcp.player)
        self.stop.assert_called_once_with(["a", "b"])

    def test_window_close_drains_queued_stop_before_disconnect(self):
        self.start_client()
        self.call("dance_save", self.program)
        del self.manager.stop_choreography  # exercise the real stop on fake data channels
        sent_before_disconnect = {}
        for rid, robot in self.manager.robots.items():
            pub = robot.conn.datachannel.pub_sub
            pub.publish_request_new = AsyncMock()
            def record(rid=rid, pub=pub):
                sent_before_disconnect[rid] = [
                    payload["header"]["identity"]["api_id"]
                    for topic, payload, *_ in pub.published if topic == RTC_TOPIC["SPORT_MOD"]]
            robot.conn.disconnect = AsyncMock(side_effect=record)
        self.call("dance_play", self.play)
        self.manager._loop.call_soon_threadsafe(time.sleep, .15)
        self.window.close()
        for rid in ("a", "b"):
            self.assertEqual(sent_before_disconnect[rid],
                             [SPORT_CMD["StopMove"], SPORT_CMD["RecoveryStand"]])

    def test_mixed_tracks_dispatch_and_release_both_robot_types(self):
        self.start_client()
        del self.manager.stop_choreography, self.manager.send_sport_cmd_fire_and_forget
        go2, g1 = self.manager.robots.values()
        g1.robot_type = "g1"
        dog, humanoid = [r.conn.datachannel.pub_sub for r in (go2, g1)]
        for pub in (dog, humanoid):
            pub.publish_request_new = AsyncMock()
        self.program["tracks"][1] = {"robot_type": "g1", "steps": [{"action": "鼓掌"}]}
        self.call("dance_save", self.program)
        self.call("dance_play", self.play)
        self.mcp.player._tick()
        until = time.monotonic() + 1
        while not humanoid.publish_request_new.await_count and time.monotonic() < until:
            time.sleep(.005)
        self.call("stop", {})
        self.window.close()
        self.assertEqual([payload["header"]["identity"]["api_id"]
                          for topic, payload, *_ in dog.published if topic == RTC_TOPIC["SPORT_MOD"]],
                         [SPORT_CMD["ContinuousGait"], SPORT_CMD["Hello"],
                          SPORT_CMD["StopMove"], SPORT_CMD["RecoveryStand"]])
        humanoid.publish_request_new.assert_awaited_once_with(
            "rt/api/arm/request", {"api_id": 7106, "parameter": {"data": 17}})
        self.assertEqual([(topic, msg["lx"], msg["ly"], msg["rx"]) for topic, msg, *_ in humanoid.published],
                         [(RTC_TOPIC["WIRELESS_CONTROLLER"], 0., 0., 0.)])

    def test_preset_update_replaces_robots_in_order_without_disclosing_secrets(self):
        self.start_client()
        for ids, exists in ((["a"], False), (["b", "a"], True)):
            result = self.call("save_preset", {"name_in_app": "群控", "robot_ids": ids})
            self.assertEqual(result["overwritten"], exists)
        with self.assertRaises(ToolError):
            self.call("save_preset", {"name_in_app": "群控", "robot_ids": ["a", "missing"]})
        for name in ("fleet_status", "list_presets"):
            text = json.dumps(self.call(name, {}))
            for private in ("hidden-token", "hidden-key", "192.168.40", "TEST1"):
                self.assertNotIn(private, text)
        saved, = ConfigManager(self.path).get_saved_configs()
        self.assertEqual([r["name"] for r in saved["robots"]], ["B", "A"])
        self.assertEqual(saved["robots"][0]["token"], "hidden-token")

    def test_edit_and_rename_preset_without_connections_or_second_prompt(self):
        entries = [r.preset_entry() for r in self.manager.robots.values()]
        self.config.save_config("旧", entries)
        picker = ConfigPickerDialog(self.config)
        self.addCleanup(picker.close)
        def edit_device():
            device = self.app.activeModalWidget()
            device._name_edit.setText("改名")
            device._ip_edit.setText("192.168.40.5")
            device._type.setCurrentIndex(1)
            device._on_save()

        def edit_config():
            preset = self.app.activeModalWidget()
            preset._name.setText("新")
            QTimer.singleShot(0, edit_device)
            preset._edit()
            preset._move(1)
            preset._save()

        with patch.object(self.manager, "add_robot") as connect:
            QTimer.singleShot(0, edit_config)
            picker._edit_config(self.config.get_saved_configs()[0])
            picker._on_ok()
            connect.assert_not_called()
        self.assertEqual(picker.selected_config["name"], "新")
        saved, = ConfigManager(self.path).get_saved_configs()
        self.assertEqual(saved["robots"][1],
                         dict(entries[0], name="改名", ip="192.168.40.5", robot_type="g1"))
        save = SaveConfigDialog(entries, existing_names=["新"])
        self.addCleanup(save.close)
        save.findChild(QComboBox).setCurrentIndex(0)
        with patch("main_window.QMessageBox.question") as ask:
            save.findChild(QPushButton, "ok").click()
            ask.assert_not_called()
        self.assertEqual(save.config_name, "新")

    def test_offline_update_preserves_unexposed_fields(self):
        self.start_client()
        original = dict(self.manager.robots["b"].preset_entry(), extra="preserved")
        self.config.save_config("旧", [original])
        for changes in ({}, {"robot_names": ["A", "B"]}, {"token": "unsafe"}):
            with self.assertRaises(ToolError):
                self.call("update_preset", dict(name_in_app="旧", **changes))
        result = self.call("update_preset", dict(name_in_app="旧", new_name="新", robot_names=["领舞"]))
        self.assertEqual(result, {"name_in_app": "新", "overwritten": True, "count": 1})
        updated, = ConfigManager(self.path).get_saved_configs()
        self.assertEqual(updated["robots"], [dict(original, name="领舞")])
        self.assertEqual(self.manager.robots["b"].name, "B")

    def test_cancel_and_write_failure_preserve_disk_and_memory(self):
        entry = self.manager.robots["a"].preset_entry()
        for name in ("A", "B"):
            self.config.save_config(name, [entry])
        original = Path(self.path).read_bytes()
        dialog = PresetEditorDialog(self.config, self.config.get_saved_configs()[0])
        dialog._remove()
        dialog.reject()
        self.assertFalse(self.config.save_config("B", [entry], previous_name="A"))
        with patch("backend.os.replace", side_effect=PermissionError):
            self.assertFalse(self.config.save_config("A", [dict(entry, name="new")]))
        self.assertEqual(Path(self.path).read_bytes(), original)
        self.assertEqual(self.config.get_saved_configs(), json.loads(original)["saved_configs"])
