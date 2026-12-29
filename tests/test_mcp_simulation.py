"""Closed-loop desktop/HTTP tests with synthetic Go2 transports and telemetry."""
import json
import math
import os
import tempfile
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from functools import partial
from pathlib import Path
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt6.QtWidgets import QApplication
from go2_simulator import SimulatedPair

import fleet_mcp
from backend import RTC_TOPIC, SPORT_CMD, ConfigManager
from main_window import MainWindow
from mcp_bridge import LocalBridge
from mcp_dance import DanceLibrary
from mcp_settings import MCPSettingsDialog


class SimulationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        dances = root / "choreo_auto"
        dances.mkdir()
        # The app and adapter cannot use the operator's discovery/config files.
        # No code path in this fixture may open a real robot connection.
        for replacement in (
            patch.object(fleet_mcp, "DIRECTORY", root),
            patch("backend.UnitreeWebRTCConnection", side_effect=AssertionError("real connection")),
            patch("main_window.ConfigManager", return_value=ConfigManager(str(root / "config.json"))),
            patch("mcp_controller.LocalBridge", partial(LocalBridge, directory=root, port=0)),
            patch("mcp_controller.DanceLibrary", partial(DanceLibrary, dances)),
        ):
            replacement.start()
            self.addCleanup(replacement.stop)
        self.window = MainWindow()
        self.addCleanup(self.window.deleteLater)
        self.manager = self.window._manager
        self.addCleanup(self.manager._thread.join, 3)
        self.addCleanup(self.window.close)
        self.pair = SimulatedPair(self.manager)
        self.addCleanup(self.pair.stop)
        self.args = self.pair.args
        self.window._mcp.bridge.start(allow_control=True)
        self.addCleanup(self.window._mcp.shutdown)
        self.assertEqual(self.window._mcp.bridge.bind_address[0], "127.0.0.1")
        self.client = ThreadPoolExecutor(max_workers=1)
        self.addCleanup(self.client.shutdown)
        self.call("select_pair", **self.args)
        self.call("refresh_avoidance", **self.args)
        status = self.until(lambda s: all(r["avoidance"]["actual"] is True for r in s["robots"]))
        self.assertEqual(status["server_version"], fleet_mcp.SERVER_VERSION)

    def call(self, tool, **args):
        # Exercise the stdio adapter's real local HTTP client. The socket thread
        # marshals back onto Qt, while RobotManager has its own asyncio thread.
        future = self.client.submit(fleet_mcp.local_call, tool, args)
        until = time.monotonic() + 4
        while not future.done() and time.monotonic() < until:
            self.app.processEvents()
            time.sleep(.002)
        return future.result(timeout=.1)

    def until(self, predicate, timeout=4):
        end = time.monotonic() + timeout
        while True:
            status = self.call("fleet_status")
            if predicate(status):
                return status
            if time.monotonic() > end:
                self.fail(json.dumps(status, ensure_ascii=False))
            time.sleep(.02)

    def wait_task(self, name, expected="ok", timeout=4):
        state = self.until(lambda s: s["last_task"]["status"] != "pending", timeout)
        self.assertEqual((state["last_task"]["name"], state["last_task"]["status"]),
                         (name, expected), state)
        return state

    def start(self, *, calibrate=False):
        if calibrate:
            self.call("calibrate_pair", **self.args, follower_side="left")
            state = self.wait_task("calibrate_pair", timeout=45)
            self.assertTrue(state["calibrated"])
            self.assertEqual(len(state["calibration"]["samples"]), 4)
            self.assertAlmostEqual(state["calibration"]["slot"]["left_m"], .593, delta=.015)
        else:
            # Seed the known odometry frame transform for fault-only scenarios.
            self.manager.set_ground_alignment(
                self.pair.leader.id, {r.id: (*r.origin, 0., 0.) for r in self.pair.robots},
                {r.id: "odom" for r in self.pair.robots})
        self.call("start_hold", **self.args)
        result = self.until(lambda s: s["hold"] == "ready")
        self.assertAlmostEqual(result["slot"]["yaw_deg"], math.degrees(self.pair.follower.heading), delta=.5)
        self.assertFalse(any(r.sticks() for r in self.pair.robots))

    def assert_stopped(self):
        self.call("stop")
        self.until(lambda s: s["hold"] == "off" and all(
            r["motion_owner"] == "idle" for r in s["robots"]))
        for robot in self.pair.robots:
            self.assertFalse(any(robot.sticks()[-1].values()))
            self.assertTrue(any(t == RTC_TOPIC["SPORT_MOD"] and
                                p["header"]["identity"]["api_id"] == SPORT_CMD["StopMove"]
                                for _, t, p in robot.packets))
            self.assertTrue(robot.avoidance)

    def test_preset_and_choreography_round_trip_with_simulated_devices(self):
        ids = [r.id for r in self.pair.robots]
        preset = dict(name_in_app="双机测试", robot_ids=ids)
        self.assertFalse(self.call("save_preset", **preset)["overwritten"])
        self.assertTrue(self.call("save_preset", **preset)["overwritten"])
        self.call("update_preset", name_in_app="双机测试", new_name="双机", robot_names=["右机", "左机"])
        saved, = self.call("list_presets")["presets"]
        self.assertEqual([r["name"] for r in saved["robots"]], ["右机", "左机"])
        self.assertEqual(self.call("connect_preset", name_in_app="双机")["robot_ids"], ids)

        example = Path(__file__).resolve().parents[1] / "examples" / "双机呼应.json"
        program = json.loads(example.read_text(encoding="utf-8"))["mcp_program"]
        self.assertTrue(self.call("dance_catalog"))
        preview = self.call("dance_preview", **program)
        self.assertEqual(self.call("dance_list")["files"], [])
        saved = self.call("dance_save", **program)
        self.assertFalse(saved["overwritten"])
        self.assertEqual(saved["duration_ms"], preview["duration_ms"])
        self.assertTrue(self.call("dance_save", **program)["overwritten"])
        filename = saved["filename"]
        self.assertEqual(self.call("dance_list")["files"], [filename])
        self.assertEqual(self.call("dance_read", filename=filename)["program"], program)
        self.call("dance_play", filename=filename, robot_ids=ids)
        self.assertEqual(self.call("dance_status")["state"], "playing")
        with self.assertRaises(fleet_mcp.ToolError):
            self.call("start_hold", **self.args)
        # Inspect dispatch on the two simulated transports, not just the UI
        # timer. The sample starts the second greeting one second later.
        def greetings(robot):
            return [stamp for stamp, topic, payload in robot.packets
                    if topic == RTC_TOPIC["SPORT_MOD"]
                    and payload["header"]["identity"]["api_id"] == SPORT_CMD["Hello"]]

        self.until(lambda _: all(greetings(r) for r in self.pair.robots))
        (first,), (second,) = [greetings(r) for r in self.pair.robots]
        self.assertLess(first, second)
        self.call("stop")
        self.assertEqual(self.call("dance_status")["state"], "stopped")
        self.until(lambda s: all(r["motion_owner"] == "idle" for r in s["robots"]))

    def test_pair_from_lidar_to_alignment_travel_and_stop(self):
        self.start(calibrate=True)
        self.call("straighten_pair", **self.args)
        turn = self.wait_task("straighten_pair")["last_motion"]
        follower = self.pair.follower
        self.assertLess(turn["robots"][follower.id]["yaw_deg"], -2.)
        self.assertEqual(turn["robots"][self.pair.leader.id]["packets"], 0)
        self.assertGreater(turn["robots"][follower.id]["packets"], 0)
        self.assertLess(abs(follower.heading), .053)
        self.assertAlmostEqual(follower.y, .593)
        self.assertFalse(any(any(p.values()) for p in self.pair.leader.sticks()))
        self.call("adjust_formation", **self.args, forward_m=-.038, left_m=.68, yaw_deg=0.)
        layout = self.wait_task("adjust_formation")["last_motion"]
        self.assertGreater(layout["motion_id"], turn["motion_id"])
        self.assertGreater(layout["robots"][follower.id]["left_m"], .03)
        self.assertAlmostEqual(follower.y, .68, delta=.051)
        before = {r.id: r.x for r in self.pair.robots}
        pending = self.call("drive_distance", **self.args, forward_m=-.10)
        state = self.wait_task("drive_distance")
        self.assertEqual(pending["motion_id"], state["last_motion"]["motion_id"])
        self.assertEqual(pending["motion_id"], state["travel"]["motion_id"])
        self.assertEqual(state["travel"]["phase"], "completed")
        for robot in self.pair.robots:
            measured = state["travel"]["robots"][robot.id]["forward_m"]
            self.assertAlmostEqual(robot.x - before[robot.id], -.10, delta=.015)
            self.assertAlmostEqual(robot.x - before[robot.id], measured, delta=.003)
        self.assert_stopped()
        self.assertEqual(self.call("fleet_status")["last_motion"], state["last_motion"])

    def test_small_heading_and_seven_centimetre_outward_request_are_not_lost_in_tolerance(self):
        follower = self.pair.follower
        follower.heading = math.radians(2.82)
        follower.start_delay = .65
        self.start()
        self.call("straighten_pair", **self.args)
        turn = self.wait_task("straighten_pair")
        self.call("adjust_formation", **self.args, forward_m=-.038, left_m=.663, yaw_deg=0.)
        layout = self.wait_task("adjust_formation")
        with self.subTest(action="straighten"):
            self.assertLessEqual(abs(turn["slot"]["yaw_deg"]), 1.5)
            self.assertGreater(turn["last_motion"]["robots"][follower.id]["packets"], 0)
        with self.subTest(action="outward"):
            self.assertAlmostEqual(follower.y - follower.origin[1], .07, delta=.02)
            self.assertAlmostEqual(layout["slot"]["left_m"], .663, delta=.02)
            self.assertAlmostEqual(follower.x, follower.origin[0], delta=.001)
        self.assertFalse(any(any(p.values()) for p in self.pair.leader.sticks()))
        self.assert_stopped()

    def test_boundary_target_preserves_clearance_after_braking(self):
        self.pair.follower.heading = math.radians(2.82)
        self.pair.follower.stop_delay = .08
        self.start()
        self.call("adjust_formation", **self.args, forward_m=0., left_m=.40, yaw_deg=0.)
        status = self.wait_task("adjust_formation", timeout=6)
        self.assertEqual(status["hold"], "ready")
        self.assertTrue(.42 <= self.pair.follower.y <= .45)
        self.assertLessEqual(abs(status["slot"]["yaw_deg"]), 1.5)
        self.assert_stopped()

    def test_timed_move_records_submitted_packets_separately_from_displacement(self):
        self.start()
        for robot in self.pair.robots:
            robot.start_delay = .65
        self.call("drive_hold", **self.args, forward_mps=-.06, left_mps=0., duration_ms=250)
        short = self.wait_task("drive_hold")["last_motion"]
        self.assertIn("未判定到位", short["message"])
        for data in short["robots"].values():
            self.assertGreater(data["packets"], 0)
            self.assertEqual(data["forward_m"], 0.)
        self.call("drive_hold", **self.args, forward_mps=-.06, left_mps=0., duration_ms=800)
        long = self.wait_task("drive_hold")["last_motion"]
        for rid, data in long["robots"].items():
            self.assertGreater(data["packets"], short["robots"][rid]["packets"])
            self.assertTrue(-.02 < data["forward_m"] < -.001, data)
        self.assert_stopped()
        self.assertEqual(self.call("fleet_status")["last_motion"], long)

    def test_stopping_after_backend_completion_does_not_relabel_it_cancelled(self):
        self.start()
        self.call("drive_hold", **self.args, forward_mps=-.06, left_mps=0., duration_ms=250)
        # Keep Qt idle until the backend withdraws input. A stop can be
        # dispatched before the next UI completion poll.
        self.window._mcp.fleet.job.result(timeout=2.)
        self.window._mcp.stop()
        state = self.call("fleet_status")
        self.assertEqual(state["last_motion"]["status"], "ok")
        self.assertEqual(state["last_task"]["name"], "stop")
        self.assertTrue(all(not any(r.sticks()[-1].values()) for r in self.pair.robots))

    def test_passive_sport_feedback_is_per_action_and_cannot_replace_lidar(self):
        topic = RTC_TOPIC["LF_SPORT_MOD_STATE"]
        leader, follower = self.pair.robots
        seen = []
        original = seen.append
        leader.subscribe(topic, original)
        self.start()
        self.call("drive_hold", **self.args, forward_mps=-.06, left_mps=0., duration_ms=250)
        for load in (44, 2, 40):
            leader.subscriptions[topic]({"data": {
                "mode": 1, "gait_type": 3, "velocity": [.03, .04, 0.],
                "position": [65., 85., .3], "foot_force": [load, 40, 40, 40]}})
            time.sleep(.01)
        result = self.wait_task("drive_hold")["last_motion"]
        self.assertEqual(len(seen), 3)
        self.assertTrue(result["brake_submitted"])
        self.assertGreaterEqual(result["after_release_s"], .65)
        self.assertTrue(result["stationary_feedback"])
        robot = result["robots"][leader.id]
        self.assertEqual(robot["pose_topic"], RTC_TOPIC["ROBOTODOM"])
        self.assertEqual(robot["sport"]["unload_reload_cycles"], [1, 0, 0, 0])
        self.assertAlmostEqual(robot["sport"]["max_body_speed_mps"], .05)
        self.assertIsNone(result["robots"][follower.id]["sport"]["unload_reload_cycles"])
        self.assertLess(abs(robot["forward_m"]), .025)
        self.assertIsNotNone(robot["at_release"])
        self.call("drive_hold", **self.args, forward_mps=.06, left_mps=0., duration_ms=200)
        next_motion = self.wait_task("drive_hold")["last_motion"]
        self.assertEqual(next_motion["robots"][leader.id]["sport"]["samples"], 0)
        self.assert_stopped()
        self.assertIs(leader.subscriptions[topic], original)
        self.assertNotIn(topic, follower.subscriptions)

    def test_body_recoil_is_retained_separately_from_failed_travel_sample(self):
        # Replay a possible between-poll rebound around the observed 4.14 cm
        # right and 3.03 cm left peaks. All feet remain loaded in this model.
        a, b = self.pair.robots
        def replay(robot, peak, final):
            def advance(now, dt):
                callback = robot.subscriptions.get(RTC_TOPIC["LF_SPORT_MOD_STATE"])
                if callback:
                    callback({"data": {"mode": 1, "foot_force": [40, 41, 42, 39]}})
                if robot._pressed is None:
                    return
                if robot._released is None:
                    t = max(0., now - robot._pressed - .34)
                    distance = min(peak, .051 * t * (1. if robot is a else .70))
                else:
                    t = now - robot._released
                    # Include a brief 1.6 cm rollback, then allow the body
                    # to settle. No reversal is requested by the controller.
                    low = .025 if robot is a else final
                    distance = (peak - (peak-low)*min(1., max(0., (t-.08)/.30))
                                + (final-low)*min(1., max(0., (t-.48)/.10)))
                robot.x = robot.origin[0] - distance
            return advance

        self.start()
        with (patch.object(a, "_advance", replay(a, .0414, .0265)),
              patch.object(b, "_advance", replay(b, .0303, .0218))):
            self.call("drive_distance", **self.args, forward_m=-.05)
            state = self.wait_task("drive_distance", "failed")
            self.assert_stopped()
        report, motion = state["travel"], state["last_motion"]
        self.assertEqual(report["failure_code"], "brake_rebound")
        self.assertEqual(report["failure_robot_id"], a.id)
        self.assertGreater(report["robots"][a.id]["rollback_m"], .015)
        self.assertTrue(motion["stationary_feedback"])
        self.assertGreaterEqual(motion["after_release_s"], .65)
        for robot, peak, final in ((a, .0414, .0265), (b, .0303, .0218)):
            item = motion["robots"][robot.id]
            self.assertAlmostEqual(item["peak"]["forward_m"], -peak, delta=.0015)
            self.assertAlmostEqual(item["forward_m"], -final, delta=.0002)
            self.assertEqual(item["sport"]["unload_reload_cycles"], [0, 0, 0, 0])
            self.assertTrue(all(p["ly"] <= 0 for p in robot.sticks()))
        self.assertEqual(self.call("fleet_status")["last_motion"], motion)

    def test_outward_request_does_not_chase_body_lean_or_mix_foot_sources(self):
        # The instrumented 6 cm sidestep saw 13 mm forward lean, 15 mm
        # lateral deflection and 1.3 degrees of twist without a visible step.
        robot = self.pair.follower
        robot.heading = start_yaw = math.radians(.85)
        low = RTC_TOPIC["LOW_STATE"]
        sport = RTC_TOPIC["LF_SPORT_MOD_STATE"]
        battery_frames = []
        battery = battery_frames.append
        robot.subscribe(low, battery)
        self.start()
        commands = []
        send = robot.publish_without_callback

        def record(topic, payload=None, msg_type=None):
            if topic == RTC_TOPIC["WIRELESS_CONTROLLER"] and any(payload.values()):
                c, s = math.cos(robot.heading), math.sin(robot.heading)
                commands.append((c*payload["ly"] + s*payload["lx"],
                                 s*payload["ly"] - c*payload["lx"], payload["rx"]))
            return send(topic, payload, msg_type)

        def lean(now, dt):
            robot.subscriptions[sport]({"data": {"mode": 0, "gait_type": 0, "foot_force": [0]*4}})
            robot.subscriptions[low]({"data": {"bms_state": {"soc": 85}, "foot_force": [45]*4}})
            if robot._pressed is not None:
                progress = min(1., max(0., (now - robot._pressed - .55)/.65))
                released = min(1., (now - robot._released)/.62) if robot._released else 0.
                robot.x = robot.origin[0] + .013 * progress - .010 * released
                robot.y = robot.origin[1] + .015 * progress - .0035 * released
                robot.heading = start_yaw - math.radians(1.3*progress - .15*released)

        with (patch.object(robot, "_advance", lean),
              patch.object(robot, "publish_without_callback", side_effect=record)):
            self.call("adjust_formation", **self.args, forward_m=-.038, left_m=.653, yaw_deg=.85)
            state = self.wait_task("adjust_formation", "failed", timeout=6.)
        self.assert_stopped()
        motion = state["last_motion"]
        sample = motion["robots"][robot.id]
        self.assertIn("停滞", motion["message"])
        self.assertTrue(motion["stationary_feedback"])
        self.assertAlmostEqual(sample["peak"]["forward_m"], .013, delta=.001)
        self.assertAlmostEqual(sample["left_m"], .0115, delta=.001)
        self.assertEqual(sample["sport"]["force_evidence"], "unsupported")
        self.assertEqual(sample["low_state"]["force_evidence"], "loaded_no_cycle")
        self.assertGreater(len(battery_frames), 5)
        self.assertIs(robot.subscriptions[low], battery)
        self.assertGreater(len(commands), 10)
        self.assertTrue(all(0. < y <= .08001 for _, y, _ in commands))
        self.assertLess(max(abs(x) for x, _, _ in commands), .001)
        self.assertTrue(all(abs(turn) < 1e-9 for _, _, turn in commands))

    def test_loss_of_avoidance_while_driving_retires_command(self):
        self.start()
        self.call("drive_distance", **self.args, forward_m=.10)
        self.until(lambda s: self.pair.leader.x > .005)
        self.pair.follower.avoidance = False
        self.call("refresh_avoidance", **self.args)
        state = self.until(lambda s: s["last_motion"]["status"] == "failed")
        self.assertEqual(state["travel"]["phase"], "failed")
        self.assertTrue(all(not any(r.sticks()[-1].values()) for r in self.pair.robots))
        with self.assertRaises(fleet_mcp.ToolError):
            self.call("drive_distance", **self.args, forward_m=.10)

    def _start_with_avoidance_permission(self):
        self.window._mcp.shutdown()
        self.window._mcp_btn.click()
        dialog = self.window.findChild(MCPSettingsDialog)
        self.assertIn(fleet_mcp.SERVER_VERSION, dialog.windowTitle())
        self.assertFalse(dialog._allow_unverified_avoidance.isChecked())
        dialog._control.setChecked(True)
        dialog._allow_unverified_avoidance.click()
        dialog._apply.click()
        self.call("select_pair", **self.args)
        a, b = self.pair.robots
        self.manager.set_avoidance(a.id, False).result(1.)
        session = self.manager.get_robot(b.id)._avoidance_session
        with patch.object(session, "_request", side_effect=TimeoutError()):
            self.assertTrue(self.manager.refresh_avoidance(b.id).result(1.).timed_out)
        initial = [self.manager.avoidance_state(r.id) for r in self.pair.robots]
        self.start()
        status = self.call("fleet_status")
        self.assertTrue(status["allow_unverified_avoidance"])
        self.assertEqual({r["id"]: r["avoidance"]["actual"] for r in status["robots"]},
                         {a.id: False, b.id: None})
        return initial

    def test_session_opt_in_covers_all_pair_motions_without_writing_avoidance(self):
        initial = self._start_with_avoidance_permission()
        a, b = self.pair.robots
        grant = self.manager._manual_hold_state["mcp_avoidance_grant"]
        self.assertTrue(grant())
        with self.assertRaises(fleet_mcp.ToolError):
            self.call("adjust_formation", **self.args, forward_m=0., left_m=1.2, yaw_deg=0.)
        self.call("straighten_pair", **self.args)
        turn = self.wait_task("straighten_pair")
        self.assertLessEqual(abs(turn["slot"]["yaw_deg"]), 1.5)
        self.call("adjust_formation", **self.args, forward_m=-.038, left_m=.663, yaw_deg=0.)
        move = self.wait_task("adjust_formation")
        self.assertAlmostEqual(move["slot"]["left_m"], .663, delta=.02)
        self.call("drive_hold", **self.args, forward_mps=.06, left_mps=0., duration_ms=300)
        drive = self.wait_task("drive_hold")
        self.assertTrue(all(r["packets"] > 0 for r in drive["last_motion"]["robots"].values()))
        self.call("drive_distance", **self.args, forward_m=.06)
        travel = self.wait_task("drive_distance")
        self.assertEqual(travel["travel"]["phase"], "completed")
        self.assertTrue(all(not any(r.sticks()[-1].values()) for r in (a, b)))
        self.assertTrue(all(self.manager.avoidance_state(r.id) is s for r, s in zip((a, b), initial)))
        self.assertFalse(a.avoidance)
        self.window._mcp_takeover.click()
        self.assertFalse(grant())
        until = time.monotonic() + 1.
        while self.manager._manual_hold_state is not None and time.monotonic() < until:
            self.app.processEvents()
            time.sleep(.01)
        self.assertIsNone(self.manager._manual_hold_state)
        self.window._mcp.bridge.start(allow_control=True)
        self.call("select_pair", **self.args)
        self.assertFalse(self.call("fleet_status")["allow_unverified_avoidance"])
        with self.assertRaisesRegex(fleet_mcp.ToolError, "避障"):
            self.call("start_hold", **self.args)

    def test_emergency_stop_revokes_override_and_stops_active_pair(self):
        self._start_with_avoidance_permission()
        grant = self.manager._manual_hold_state["mcp_avoidance_grant"]
        self.call("drive_hold", **self.args, forward_mps=.06, left_mps=0., duration_ms=800)
        self.until(lambda s: all(r.sticks() and any(r.sticks()[-1].values()) for r in self.pair.robots))
        self.window._mcp_estop.click()
        self.assertFalse(grant())
        self.assertFalse(self.window._mcp.bridge.is_listening())
        deadline = time.monotonic() + 2.
        while time.monotonic() < deadline and self.manager._manual_hold_state is not None:
            self.app.processEvents()
            time.sleep(.01)
        self.assertIsNone(self.manager._manual_hold_state)
        for r in self.pair.robots:
            self.assertFalse(any(r.sticks()[-1].values()))
        self.assertFalse(self.pair.leader.avoidance)

    def test_opt_in_does_not_allow_motion_after_feedback_loss(self):
        self._start_with_avoidance_permission()
        self.call("drive_distance", **self.args, forward_m=.1)
        self.until(lambda s: self.pair.leader.x > .005)
        self.pair.follower.feedback = False
        self.wait_task("drive_distance", "failed")
        self.assertTrue(all(not any(r.sticks()[-1].values()) for r in self.pair.robots))
        self.assertFalse(self.pair.leader.avoidance)

    def test_delayed_pair_reaches_target_when_both_make_progress(self):
        for robot in self.pair.robots:
            robot.start_delay = .60
            robot.stop_delay = .08
        self.start()
        self.call("drive_distance", **self.args, forward_m=.10)
        state = self.wait_task("drive_distance")
        for robot in self.pair.robots:
            self.assertAlmostEqual(robot.x - robot.origin[0], .10, delta=.015)
            self.assertGreater(state["travel"]["drive_packets"][robot.id], 20)
        self.assert_stopped()

    def test_distance_cannot_claim_a_step_when_four_feet_stay_loaded(self):
        # The pose stream alone reaches its target. Only the follower has
        # full low-state coverage. Sport-mode zero placeholders are distinct.
        robot = self.pair.follower
        self.start()
        advance = robot._advance

        def steady_load(now, dt):
            advance(now, dt)
            for name, force in (("LOW_STATE", [40, 42, 38, 44]), ("LF_SPORT_MOD_STATE", [0]*4)):
                if callback := robot.subscriptions.get(RTC_TOPIC[name]):
                    callback({"data": {"stamp": now, "foot_force": force}})

        with patch.object(robot, "_advance", side_effect=steady_load):
            self.call("drive_distance", **self.args, forward_m=-.05)
            state = self.wait_task("drive_distance", "failed")
        travel = state["travel"]
        self.assertEqual(travel["failure_code"], "step_unconfirmed")
        self.assertEqual(travel["failure_robot_id"], robot.id)
        self.assertEqual(travel["phase"], "failed")
        self.assertTrue(state["last_motion"]["stationary_feedback"])
        self.assertAlmostEqual(travel["robots"][robot.id]["forward_m"], -.05, delta=.015)
        self.assertTrue(all(p["ly"] <= 0 for p in robot.sticks()))
        self.assert_stopped()

    def test_distance_paces_the_leading_robot_without_accelerating_the_lagging_peer(self):
        a, b = self.pair.robots
        b.start_delay = .08
        b.gain = .88
        a.stop_delay = b.stop_delay = .14
        self.start()
        self.call("drive_distance", **self.args, forward_m=-.10)
        state = self.wait_task("drive_distance")
        for robot in (a, b):
            self.assertAlmostEqual(robot.x-robot.origin[0], -.10, delta=.015)
            self.assertTrue(all(p["ly"] <= 0 and math.hypot(p["lx"], p["ly"]) <= .100001
                                for p in robot.sticks()))
        self.assertTrue(any(-.095 < p["ly"] < 0. for p in a.sticks()))
        self.assertLess(state["travel"]["progress_gap_m"], .012)
        self.assert_stopped()

    def test_formation_feedback_failure_preserves_command_outcome(self):
        self.start()
        self.call("adjust_formation", **self.args, forward_m=-.038, left_m=.73, yaw_deg=6.)
        self.until(lambda s: self.pair.follower.y > .598)
        self.pair.follower.feedback = False
        status = self.until(lambda s: s["hold"] == "off")
        self.assertEqual(status["last_task"]["name"], "adjust_formation")
        self.assertEqual(status["last_task"]["status"], "failed")
        self.assertIn("位姿", status["last_motion"]["message"])
        self.assertFalse(any(self.pair.follower.sticks()[-1].values()))
        self.call("stop")
        self.assertEqual(self.call("fleet_status")["last_motion"], status["last_motion"])

    def test_rejected_brake_is_not_an_arrival_and_disallows_more_motion(self):
        self.start()
        follower = self.pair.follower
        send = follower.publish_without_callback

        def reject_brake(topic, data=None, msg_type=None):
            if topic == RTC_TOPIC["SPORT_MOD"] and data["header"]["identity"]["api_id"] == SPORT_CMD["StopMove"]:
                return False
            return send(topic, data, msg_type)

        with patch.object(follower, "publish_without_callback", side_effect=reject_brake):
            self.call("drive_distance", **self.args, forward_m=-.06)
            state = self.until(lambda s: s["hold"] == "off")
        self.assertEqual(state["last_motion"]["status"], "failed")
        self.assertIn("停车", state["last_motion"]["message"])
        self.assertEqual(state["travel"]["phase"], "failed")
        with self.assertRaises(fleet_mcp.ToolError):
            self.call("drive_hold", **self.args, forward_mps=.06, left_mps=0., duration_ms=250)
        for r in self.pair.robots:
            self.assertFalse(any(r.sticks()[-1].values()))

    def test_late_coast_does_not_finish_successfully_or_restart(self):
        self.start()
        for robot in self.pair.robots:
            robot.stop_delay = .6
        self.call("drive_distance", **self.args, forward_m=-.06)
        state = self.wait_task("drive_distance", "failed")
        self.assertIn("超限", state["travel"]["reason"])
        self.assert_stopped()
        for robot in self.pair.robots:
            self.assertFalse(any(p["ly"] > 0 for p in robot.sticks()))

    def test_local_takeover_during_measured_move(self):
        self.start()
        self.call("drive_distance", **self.args, forward_m=.1)
        self.until(lambda s: self.pair.leader.x > .005)
        self.window._mcp_takeover.click()
        self.assertFalse(self.window._mcp.bridge.is_listening())
        self.assertFalse(self.window._mcp.frozen)
        until = time.monotonic() + 1.
        while self.manager._manual_hold_state is not None and time.monotonic() < until:
            self.app.processEvents()
            time.sleep(.01)
        self.assertIsNone(self.manager._manual_hold_state)
        for robot in self.pair.robots:
            self.assertFalse(any(robot.sticks()[-1].values()))
            self.assertLess(robot.x - robot.origin[0], .04)

    def test_stick_dead_zone_prevents_false_arrival(self):
        self.start()
        for robot in self.pair.robots:
            robot.dead_zone = .11
        self.call("drive_distance", **self.args, forward_m=-.10)
        state = self.wait_task("drive_distance", "failed")
        for robot in self.pair.robots:
            self.assertGreater(state["travel"]["drive_packets"][robot.id], 0)
            self.assertEqual(robot.x, robot.origin[0])
        self.assert_stopped()

    def test_compact_motion_keeps_initial_input_above_the_observed_plateau(self):
        follower = self.pair.follower
        follower.heading = math.radians(5.1)
        self.start()
        # The observed plateaus can be reproduced with these synthetic
        # thresholds. They are not assumed to be firmware constants.
        follower.dead_zone = .11
        self.call("straighten_pair", **self.args)
        turned = self.wait_task("straighten_pair")["last_motion"]["robots"][follower.id]
        self.assertLess(abs(math.degrees(follower.heading)), 1.5)
        self.assertLessEqual(max(abs(p["rx"]) for p in follower.sticks()), math.radians(5.) / .45 + 1e-8)
        self.assertTrue(all(p["lx"] == p["ly"] == 0. for p in follower.sticks()))
        self.assertAlmostEqual(turned["peak"]["yaw_deg"], turned["yaw_deg"], delta=.1)
        self.assertTrue(turned["stick"]["first"]["rx"] > .11)
        self.assertFalse(turned["sport"]["samples"])
        follower.dead_zone = .07
        follower.start_delay = .65
        offset = len(follower.sticks())
        self.call("adjust_formation", **self.args, forward_m=-.038, left_m=.661, yaw_deg=0.)
        moved = self.wait_task("adjust_formation")["last_motion"]
        samples = follower.sticks()[offset:]
        self.assertAlmostEqual(follower.y - follower.origin[1], .068, delta=.02)
        self.assertTrue(all(p["lx"] <= 0. for p in samples))
        magnitudes = [math.hypot(p["lx"], p["ly"]) for p in samples]
        self.assertLessEqual(max(magnitudes), magnitudes[0] + 1e-7)
        self.assertLessEqual(max(magnitudes), .10 + 1e-7)
        self.assertEqual(moved["robots"][self.pair.leader.id]["packets"], 0)
        self.assert_stopped()

    def test_inward_step_still_tapers_and_stops_without_restarting(self):
        follower = self.pair.follower
        follower.heading = math.radians(2.82)
        follower.start_delay = .65
        follower.dead_zone = .05
        self.start()
        self.call("adjust_formation", **self.args, forward_m=-.038, left_m=.523, yaw_deg=0.)
        status = self.wait_task("adjust_formation", "failed", timeout=6)
        motion = status["last_motion"]
        self.assertIn("停滞", motion["message"])
        self.assertLess(motion["elapsed_s"], 4.)
        self.assertTrue(-.05 < motion["robots"][follower.id]["left_m"] < -.015)
        self.assertFalse(any(follower.sticks()[-1].values()))
        self.assert_stopped()

    def test_one_stalled_robot_stops_moving_peer(self):
        self.start()
        self.pair.follower.gain = 0.
        self.call("drive_distance", **self.args, forward_m=.10)
        self.wait_task("drive_distance", "failed")
        self.assert_stopped()
        self.assertGreater(self.pair.leader.x, 0.)
        self.assertLess(self.pair.leader.x, .045)
        self.assertEqual(self.pair.follower.x, self.pair.follower.origin[0])

    def test_stop_during_post_failure_review_preserves_the_original_fault(self):
        self.start()
        for robot in self.pair.robots:
            robot.gain = 0.
        self.call("drive_distance", **self.args, forward_m=-.05)
        failed = self.until(lambda s: s["travel"]["phase"] == "failed")
        self.assertEqual(failed["last_task"]["status"], "pending")
        self.assertTrue(failed["last_motion"]["brake_submitted"])
        self.assert_stopped()
        stopped = self.call("fleet_status")
        self.assertEqual(stopped["travel"], failed["travel"])
        self.assertEqual(stopped["last_motion"]["status"], "failed")
        self.assertEqual(stopped["last_task"]["name"], "stop")

    def test_stop_during_post_stall_review_keeps_the_formation_failure(self):
        self.start()
        self.pair.follower.gain = 0.
        self.call("straighten_pair", **self.args)
        state = self.until(lambda s: s["last_motion"]["brake_submitted"] is True)
        self.assertEqual(state["hold"], "adjusting")
        self.assertEqual(self.manager._manual_hold_state["formation_result"], "stalled")
        self.assert_stopped()
        motion = self.call("fleet_status")["last_motion"]
        self.assertEqual(motion["status"], "failed")
        self.assertIn("停滞", motion["message"])

    def test_feedback_loss_during_motion_stops_and_does_not_resume(self):
        self.start()
        self.call("drive_distance", **self.args, forward_m=-.10)
        self.until(lambda s: self.pair.leader.x < -.005)
        self.pair.follower.feedback = False
        self.wait_task("drive_distance", "failed")
        self.assert_stopped()
        self.pair.follower.feedback = True
        counts = [len(r.sticks()) for r in self.pair.robots]
        time.sleep(.20)
        self.assertEqual([len(r.sticks()) for r in self.pair.robots], counts)
