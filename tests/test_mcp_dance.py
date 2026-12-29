"""Offline round trips through the MCP tools, filesystem and native choreography model."""
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from choreography import ChoreoScript, get_fixed_duration_ms
from fleet_mcp import ToolError, rpc
from mcp_dance import DanceLibrary


class DanceToolsTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.library = DanceLibrary(self.root)
        self.call = self.library.dispatch
        self.program = {"name": "双机问候", "bpm": 120, "tracks": [
            {"robot_type": "go2", "repeat": 2, "steps": [
                {"action": "Hello"}, {"action": "wait", "beats": 1},
                {"action": "turn_left", "beats": 2, "speed": .2}]},
            {"robot_type": "g1", "steps": [{"action": "鼓掌"}, {"action": "高挥手"}]},
        ]}

    def test_tools_and_native_round_trip(self):
        reply = rpc({"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                     "params": {"name": "dance_preview", "arguments": self.program}}, self.call)
        self.assertFalse(reply["result"]["isError"])
        preview = json.loads(reply["result"]["content"][0]["text"])
        self.assertEqual(preview["duration_ms"], 20000)
        self.assertEqual(preview["start_ms"], [[0, 5000, 5500, 6500, 11500, 12000], [0, 10000]])
        self.assertEqual(self.call("dance_list", {}), {"files": []})
        saved = self.call("dance_save", self.program)
        self.assertFalse(saved["overwritten"])
        filename = saved["filename"]
        self.assertEqual(filename, "双机问候.json")
        self.assertEqual(self.call("dance_list", {})["files"], [filename])
        native = ChoreoScript.load(str(self.root / filename))
        self.assertEqual(native.to_dict(), preview["script"])
        move = native.tracks[0].steps[2]
        self.assertEqual(move.parameters, {"lx": 0, "ly": 0, "rx": -1, "speed": .2})
        self.assertEqual(self.library.load(filename).to_dict(), native.to_dict())
        read = self.call("dance_read", {"filename": filename})
        self.assertEqual(read["program"], self.program)
        self.assertEqual(self.call("dance_preview", read["program"]), preview)
        read["program"]["tracks"][0]["steps"][0] = {"action": "Dance1"}
        self.assertTrue(self.call("dance_save", read["program"])["overwritten"])
        self.assertEqual(self.library.load(filename).tracks[0].steps[0].duration_ms, 20000)

    def test_editable_beats_follow_native_steps_after_local_changes(self):
        filename = self.call("dance_save", self.program)["filename"]
        path = self.root / filename
        edited = json.loads(path.read_text("utf-8"))
        edited["tracks"][0]["steps"][1]["duration_ms"] = 900
        path.write_text(json.dumps(edited), "utf-8")
        read = self.call("dance_read", {"filename": filename})
        self.assertNotIn("bpm", read["program"])
        self.assertEqual(read["program"]["tracks"][0]["steps"][1]["duration_ms"], 900)
        self.assertEqual(self.call("dance_preview", read["program"])["script"], read["script"])

    def test_all_catalog_actions_round_trip_at_native_durations(self):
        fixed = self.call("dance_catalog", {})["fixed"]
        for robot, actions in fixed.items():
            steps = [{"action": row["action"]} for row in actions]
            saved = self.call("dance_save", {"name": robot, "tracks": [{"robot_type": robot, "steps": steps}]})
            for step, row in zip(self.library.load(saved["filename"]).tracks[0].steps, actions, strict=True):
                self.assertEqual(step.duration_ms, row["duration_ms"])
                self.assertEqual(step.duration_ms, get_fixed_duration_ms(step.action_type, step.api_id))

    def test_beat_boundaries_do_not_drift_across_repeats(self):
        self.program.update(bpm=137, tracks=[{"robot_type": "go2", "repeat": 8,
                                              "steps": [{"action": "wait", "beats": .5}] * 16}])
        preview = self.call("dance_preview", self.program)
        self.assertEqual(preview["duration_ms"], round(64 * 60000 / 137))

    def test_slow_beats_cannot_generate_an_unreadable_wait(self):
        step = {"action": "wait", "beats": 60}
        self.program.update(bpm=30, tracks=[{"robot_type": "go2", "steps": [step]}])
        saved = self.call("dance_save", self.program)
        step["beats"] = 64
        with self.assertRaisesRegex(ToolError, "120000"):
            self.call("dance_save", self.program)
        self.assertEqual(self.library.load(saved["filename"]).total_duration_ms(), 120000)

    def test_bad_steps_rejected_before_saving(self):
        invalid = [
            {"action": "FrontFlip"}, {"action": "鼓掌"}, {"action": "Hello", "duration_ms": 1},
            {"action": "Hello", "beats": 1}, {"action": "wait", "beats": True},
            {"action": "wait", "duration_ms": 300, "beats": 1}, {"action": "wait"},
            {"action": "wait", "duration_ms": 500, "speed": .1},
            {"action": "forward", "speed": .31, "duration_ms": 100},
            {"action": "right", "speed": .2, "duration_ms": 2001},
            {"action": "left", "speed": float("nan"), "duration_ms": 100},
            {"action": "turn_right", "beats": 1}, {"action": "Hello", "api_id": 1},
        ]
        for step in invalid:
            with self.subTest(step=step), self.assertRaises(ToolError):
                self.program["tracks"][0]["steps"] = [step]
                self.call("dance_save", self.program)
        self.assertEqual(list(self.root.iterdir()), [])

    def test_limits_and_missing_bpm(self):
        del self.program["bpm"]
        with self.assertRaises(ToolError):
            self.call("dance_save", self.program)
        for steps in [[{"action": "wait", "duration_ms": 100}] * 17, [{"action": "Dance2"}] * 2]:
            with self.assertRaises(ToolError):
                self.program["tracks"] = [{"robot_type": "go2", "steps": steps, "repeat": 8}]
                self.call("dance_save", self.program)

    def test_revalidate_file_before_play_or_overwrite(self):
        path = self.root / "双机问候.json"
        for changes in [{"action_type": "audio"}, {"api_id": 99999}, {"duration_ms": 100},
                        {"parameters": {"local_path": "arbitrary.wav"}}]:
            native = self.call("dance_preview", self.program)["script"]
            native["tracks"][0]["steps"][0].update(changes)
            original = json.dumps(native)
            path.write_text(original, "utf-8")
            with self.subTest(changes=changes), self.assertRaises(ToolError):
                self.library.load(path.name)
            with self.assertRaises(ToolError):
                self.call("dance_save", self.program)
            self.assertEqual(path.read_text("utf-8"), original)
        path.write_text("{}", "utf-8")
        with self.assertRaises(ToolError):
            self.call("dance_save", self.program)
        self.assertEqual(path.read_text("utf-8"), "{}")

    def test_no_traversal_or_link(self):
        for name in ("../x", "C:\\x", "/x", "a/b", "NUL", "a:b", "x.", " x", "x\0"):
            with self.subTest(name=name), self.assertRaises(ToolError):
                self.call("dance_save", {**self.program, "name": name})
            with self.assertRaises(ToolError):
                self.library.load(name + ".json")
        target = self.root / self.call("dance_save", self.program)["filename"]
        link = self.root / "链接.json"
        try:
            link.symlink_to(target)
        except OSError:
            self.skipTest("No symlink support")
        with self.assertRaises(ToolError):
            self.library.load(link.name)
        with self.assertRaises(ToolError):
            self.call("dance_save", {**self.program, "name": "链接"})
        self.assertTrue(link.is_symlink())

    def test_failed_replace_keeps_original_and_cleans_temp(self):
        path = self.root / self.call("dance_save", self.program)["filename"]
        before = path.read_bytes()
        with patch("mcp_dance.os.replace", side_effect=PermissionError), self.assertRaises(ToolError):
            self.call("dance_save", {**self.program, "bpm": 180})
        self.assertEqual(path.read_bytes(), before)
        self.assertEqual(list(self.root.iterdir()), [path])
