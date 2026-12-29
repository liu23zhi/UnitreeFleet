"""Application side of MCP: real UI, isolated files, no live robot transport."""
import json
import os
import tempfile
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from functools import partial
from pathlib import Path
from unittest.mock import AsyncMock, Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt6.QtCore import QTimer
from PyQt6.QtWidgets import QApplication, QComboBox, QPushButton
from test_relative_position_backend import _FakeRobot

import fleet_mcp
from backend import RTC_TOPIC, SPORT_CMD, STATUS_CONNECTED, ConfigManager, RobotInfo
from choreography import ChoreoEditorDialog, ChoreoLibraryDialog, ChoreoScript
from dialogs import PresetEditorDialog
from fleet_mcp import ToolError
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

    def test_authoring_without_motion_and_hot_update(self):
        self.assertFalse(self.mcp.bridge.is_listening())
        self.window._mcp_btn.click()
        settings = self.window.findChild(MCPSettingsDialog)
        self.addCleanup(settings.close)
        settings._apply.click()
        self.assertTrue(self.mcp.bridge.token)
        self.assertFalse(self.call("fleet_status", {})["allow_control"])
        self.call("dance_save", self.program)
        self.assertTrue(ChoreoScript.load(str(self.directory / "问候.json")).has_any_steps())
        for name, args in [("dance_play", self.play), ("connect_preset", {"name_in_app": "X"}),
                           ("save_preset", {"name_in_app": "X", "robot_ids": ["a"]})]:
            with self.assertRaisesRegex(ToolError, "允许"):
                self.call(name, args)
        self.send.assert_not_called()
        settings._auth.setChecked(False)
        settings._control.setChecked(True)
        settings._apply.click()
        self.assertFalse(self.mcp.bridge.token)
        self.assertTrue(self.call("fleet_status", {})["allow_control"])
        self.assertEqual(self.call("dance_play", self.play)["state"], "playing")
        self.mcp.player._tick()
        self.assertEqual(self.send.call_args.args[:2], (["a"], SPORT_CMD["Hello"]))
        self.assertEqual(self.manager.motion_status("b").owner, "choreography")
        settings._control.setChecked(False)
        settings._apply.click()
        self.assertEqual(self.call("dance_status", {})["state"], "stopped")
        self.stop.assert_called_once_with(["a", "b"])
        self.assertIsNone(self.manager._playback_lease)
        self.assertIsNone(self.mcp.player)
        settings._stop.click()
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
        self.mcp.bridge.start(allow_control=True)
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
        self.mcp.bridge.start(allow_control=True)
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
        self.window._mcp_stop.click()
        self.assertEqual(self.call("dance_status", {})["state"], "stopped")

    def test_local_takeover_and_service_shutdown_retire_only_owned_playback(self):
        self.mcp.bridge.start(allow_control=True)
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
        self.mcp.bridge.start(allow_control=True)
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
        self.mcp.bridge.start(allow_control=True)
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
        self.mcp.bridge.start(allow_control=True)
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
        self.mcp.bridge.start(allow_control=True)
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
