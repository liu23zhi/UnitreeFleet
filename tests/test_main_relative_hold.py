import json
import math
import os
import time
import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock, patch

import numpy as np

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt6.QtWidgets import QApplication

with patch("logging.handlers.RotatingFileHandler",
           return_value=__import__("logging").NullHandler()):
    import backend
    from backend import ROBOT_TYPE_GO2, STATUS_CONNECTED, RobotInfo, RobotManager
    from lidar_mapping import PlanarPosePreview
    from main_window import ControlPanel, LogPanel
from unitree_webrtc_connect.constants import RTC_TOPIC, SPORT_CMD

from test_relative_position_backend import _FakeRobot


class MainRelativeHoldTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.manager = RobotManager()
        self.robots = {}
        for robot_id in ("reference", "follower"):
            robot = RobotInfo(robot_id, robot_id, ROBOT_TYPE_GO2)
            robot.status = STATUS_CONNECTED
            robot.conn = _FakeRobot(robot_id)
            self.manager.robots[robot_id] = robot
            self.robots[robot_id] = robot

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
        self.fail("manual relative hold telemetry did not start")

    def _publish_pose(self, robot_id, x=0.0, y=0.0):
        callback = self.robots[robot_id].conn.datachannel.pub_sub.subscriptions[
            RTC_TOPIC["LIDAR_LOCALIZATION_ODOM"]]
        callback({"header": {"frame_id": "odom"}, "pose": {"pose": {
            "position": {"x": x, "y": y, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        }}})

    def _sport_payloads(self, robot_id, api_id):
        entries = self.robots[robot_id].conn.datachannel.pub_sub.published
        return [
            json.loads(data["parameter"])
            for topic, data, *_ in entries
            if topic == RTC_TOPIC["SPORT_MOD"]
            and data["header"]["identity"]["api_id"] == api_id
        ]

    def _hold_commands(self, robot_id):
        entries = self.robots[robot_id].conn.datachannel.pub_sub.published
        result = []
        for topic, data, *_ in entries:
            if topic != RTC_TOPIC["WIRELESS_CONTROLLER"]:
                continue
            result.append({
                "x": data.get("ly", 0.0) * backend._FORMATION_CRUISE_SPEED_MPS,
                "y": -data.get("lx", 0.0) * backend._FORMATION_CRUISE_SPEED_MPS,
                "z": -data.get("rx", 0.0) * backend._FORMATION_JOYSTICK_YAW_RATE_RAD_S,
            })
        return result

    def _start_idle_calibrated_hold(self):
        self.manager.set_ground_alignment(
            "reference",
            {"reference": (0.0, 0.0, 0.0, 0.0),
             "follower": (0.0, -1.0, 0.0, 0.0)},
            {"reference": "odom", "follower": "odom"},
        )
        startup = self.manager.start_manual_relative_position_hold(
            ["reference", "follower"], "reference")
        self._wait_for_subscriptions()
        self._publish_pose("reference")
        self._publish_pose("follower")
        self.assertEqual(startup.result(timeout=2), "manual")

    def _publish_until(self, condition, timeout=2.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._publish_pose("reference")
            self._publish_pose("follower")
            if condition():
                return True
            time.sleep(0.02)
        return condition()

    def test_idle_hold_auto_corrects_small_relative_shift_from_point_clouds(self):
        corrected = (0.0, -1.1, 0.0, 0.0)

        async def fake_attach(robot_id, callback):
            del robot_id
            callback(
                np.array([[0.0, 0.0, 0.1], [0.2, 0.0, 0.1]]),
                SimpleNamespace(frame_id="odom", robot_center=(0.0, 0.0, 0.3)),
            )

        async def fake_detach(robot_id, callback):
            del robot_id, callback

        with (
            patch.multiple(
                "backend",
                _AUTO_CORRECTION_IDLE_S=0.05,
                _AUTO_CORRECTION_INTERVAL_S=0.6,
                _AUTO_CORRECTION_CAPTURE_S=0.3,
                _AUTO_CORRECTION_MIN_FRAMES=1,
                _AUTO_CORRECTION_MIN_POINTS=1,
            ),
            patch.object(self.manager, "_attach_lidar_preview", side_effect=fake_attach),
            patch.object(self.manager, "_detach_lidar_preview", side_effect=fake_detach),
            patch("lidar_mapping.estimate_planar_preview",
                  return_value=PlanarPosePreview((corrected,))) as solver,
        ):
            self._start_idle_calibrated_hold()
            self.assertTrue(self._publish_until(
                lambda: self.manager.ground_alignment[1]["follower"] == corrected))
            self.assertGreaterEqual(solver.call_count, 1)
        self.assertEqual(self.manager.ground_alignment[1]["follower"], corrected)

    def test_idle_auto_correction_uses_current_calibration_to_resolve_multiple_candidates(self):
        corrected = (0.0, -1.1, 0.0, 0.0)
        far_alias = (0.0, 0.5, 0.0, 0.0)

        async def fake_attach(robot_id, callback):
            del robot_id
            callback(
                np.array([[0.0, 0.0, 0.1], [0.2, 0.0, 0.1]]),
                SimpleNamespace(frame_id="odom", robot_center=(0.0, 0.0, 0.3)),
            )

        async def fake_detach(robot_id, callback):
            del robot_id, callback

        with (
            patch.multiple(
                "backend",
                _AUTO_CORRECTION_IDLE_S=0.05,
                _AUTO_CORRECTION_INTERVAL_S=0.6,
                _AUTO_CORRECTION_CAPTURE_S=0.3,
                _AUTO_CORRECTION_MIN_FRAMES=1,
                _AUTO_CORRECTION_MIN_POINTS=1,
            ),
            patch.object(self.manager, "_attach_lidar_preview", side_effect=fake_attach),
            patch.object(self.manager, "_detach_lidar_preview", side_effect=fake_detach),
            patch("lidar_mapping.estimate_planar_preview",
                  return_value=PlanarPosePreview((far_alias, corrected))) as solver,
        ):
            self._start_idle_calibrated_hold()
            self.assertTrue(self._publish_until(
                lambda: self.manager.ground_alignment[1]["follower"] == corrected))
            self.assertGreaterEqual(solver.call_count, 1)
        self.assertEqual(self.manager.ground_alignment[1]["follower"], corrected)

    def test_idle_auto_correction_rejects_two_candidates_near_calibration(self):
        first = (0.0, -1.1, 0.0, 0.0)
        second = (0.0, -0.9, 0.0, 0.0)

        async def fake_attach(robot_id, callback):
            del robot_id
            callback(
                np.array([[0.0, 0.0, 0.1], [0.2, 0.0, 0.1]]),
                SimpleNamespace(frame_id="odom", robot_center=(0.0, 0.0, 0.3)),
            )

        async def fake_detach(robot_id, callback):
            del robot_id, callback

        with (
            patch.multiple(
                "backend",
                _AUTO_CORRECTION_IDLE_S=0.05,
                _AUTO_CORRECTION_INTERVAL_S=0.6,
                _AUTO_CORRECTION_CAPTURE_S=0.3,
                _AUTO_CORRECTION_MIN_FRAMES=1,
                _AUTO_CORRECTION_MIN_POINTS=1,
            ),
            patch.object(self.manager, "_attach_lidar_preview", side_effect=fake_attach),
            patch.object(self.manager, "_detach_lidar_preview", side_effect=fake_detach),
            patch("lidar_mapping.estimate_planar_preview",
                  return_value=PlanarPosePreview((first, second))) as solver,
        ):
            self._start_idle_calibrated_hold()
            self.assertTrue(self._publish_until(lambda: solver.call_count >= 1))
            time.sleep(0.15)
            self._publish_pose("reference")
            self._publish_pose("follower")
        self.assertEqual(self.manager.ground_alignment[1]["follower"], (0.0, -1.0, 0.0, 0.0))

    def test_idle_auto_correction_rejects_implausibly_large_shift(self):
        original = (0.0, -1.0, 0.0, 0.0)
        rejected = (0.0, -1.5, 0.0, 0.0)

        async def fake_attach(robot_id, callback):
            del robot_id
            callback(
                np.array([[0.0, 0.0, 0.1], [0.2, 0.0, 0.1]]),
                SimpleNamespace(frame_id="odom", robot_center=(0.0, 0.0, 0.3)),
            )

        async def fake_detach(robot_id, callback):
            del robot_id, callback

        with (
            patch.multiple(
                "backend",
                _AUTO_CORRECTION_IDLE_S=0.05,
                _AUTO_CORRECTION_INTERVAL_S=0.6,
                _AUTO_CORRECTION_CAPTURE_S=0.3,
                _AUTO_CORRECTION_MIN_FRAMES=1,
                _AUTO_CORRECTION_MIN_POINTS=1,
            ),
            patch.object(self.manager, "_attach_lidar_preview", side_effect=fake_attach),
            patch.object(self.manager, "_detach_lidar_preview", side_effect=fake_detach),
            patch("lidar_mapping.estimate_planar_preview",
                  return_value=PlanarPosePreview((rejected,))) as solver,
        ):
            self._start_idle_calibrated_hold()
            self.assertTrue(self._publish_until(lambda: solver.call_count >= 1))
            time.sleep(0.15)
            self._publish_pose("reference")
            self._publish_pose("follower")
        self.assertEqual(self.manager.ground_alignment[1]["follower"], original)

    def test_idle_correction_measures_displacement_at_the_robot_not_odom_zero(self):
        self._start_idle_calibrated_hold()
        state = self.manager._manual_hold_state
        angle = math.radians(6)
        # A yaw correction at an odometry origin 5 m away moves the dog
        # by 52 cm. The same rotation about its own center moves it by 0 cm.
        around_origin = (0., -1., 0., angle)
        around_body = (5. * (1. - math.cos(angle)), -1. - 5. * math.sin(angle), 0., angle)

        async def attach(rid, callback):
            callback(np.array([[0., 0., .1]]),
                     SimpleNamespace(frame_id="odom", robot_center=(5., 0., .3)))

        with (patch.multiple("backend", _AUTO_CORRECTION_MIN_FRAMES=1,
                             _AUTO_CORRECTION_MIN_POINTS=1),
              patch.object(self.manager, "_attach_lidar_preview", side_effect=attach),
              patch.object(self.manager, "_detach_lidar_preview", new=AsyncMock()),
              patch("lidar_mapping.estimate_planar_preview",
                    return_value=PlanarPosePreview((around_origin, around_body)))):
            self.manager._submit(self.manager._auto_correct_relative_position(state)).result(2)
        self.assertEqual(self.manager.ground_alignment[1]["follower"], around_body)

    def test_idle_correction_discards_capture_when_robot_moved_during_solve(self):
        self._start_idle_calibrated_hold()
        state = self.manager._manual_hold_state

        async def attach(rid, callback):
            callback(np.array([[0., 0., .1]]),
                     SimpleNamespace(frame_id="odom", robot_center=(0., 0., .3)))

        def solve(*args, **kwargs):
            async def shift():
                state["latest_poses"]["reference"] = (0.12, 0., 0.)
            self.manager._submit(shift()).result(1)
            return PlanarPosePreview(((0., -1.08, 0., 0.),))

        with (patch.multiple("backend", _AUTO_CORRECTION_MIN_FRAMES=1,
                             _AUTO_CORRECTION_MIN_POINTS=1),
              patch.object(self.manager, "_attach_lidar_preview", side_effect=attach),
              patch.object(self.manager, "_detach_lidar_preview", new=AsyncMock()),
              patch("lidar_mapping.estimate_planar_preview", side_effect=solve)):
            self.manager._submit(self.manager._auto_correct_relative_position(state)).result(2)
        self.assertEqual(self.manager.ground_alignment[1]["follower"], (0., -1., 0., 0.))

    def test_recent_structure_needs_two_consistent_idle_captures_before_update(self):
        self._start_idle_calibrated_hold()
        state = self.manager._manual_hold_state
        original = (0., -1., 0., 0.)
        noisy = (0., -.921, 0., math.radians(3.2))
        corrected = (0., -1.05, 0., 0.)
        active = set()

        async def attach(rid, cb):
            self.assertFalse(active)
            active.add(rid)
            cb(np.array([[0., 0., .1]]),
               SimpleNamespace(frame_id="odom", robot_center=(0., 0., .3)))

        async def detach(rid, cb):
            active.remove(rid)

        previews = [PlanarPosePreview((pose,), reason="recent_structure", reciprocal=True)
                    for pose in (noisy, corrected, corrected)]
        with (patch.multiple("backend", _AUTO_CORRECTION_MIN_FRAMES=1,
                             _AUTO_CORRECTION_MIN_POINTS=1),
              patch.object(self.manager, "_attach_lidar_preview", side_effect=attach),
              patch.object(self.manager, "_detach_lidar_preview", side_effect=detach),
              patch("lidar_mapping.estimate_planar_preview", side_effect=previews)):
            for expected in (original, original, corrected):
                self.manager._submit(self.manager._auto_correct_relative_position(state)).result(2)
                self.assertEqual(self.manager.ground_alignment[1]["follower"], expected)
                self.assertFalse(active)

    def test_idle_replayed_map_is_not_a_new_measurement(self):
        self._start_idle_calibrated_hold()
        state = self.manager._manual_hold_state

        async def attach(rid, callback):
            for _ in range(2):
                callback(np.array([[1., 2., .4]]),
                         SimpleNamespace(frame_id="odom", robot_center=(0., 0., .3)))

        with (patch.multiple("backend", _AUTO_CORRECTION_MIN_FRAMES=2,
                             _AUTO_CORRECTION_MIN_POINTS=1),
              patch.object(self.manager, "_attach_lidar_preview", side_effect=attach),
              patch.object(self.manager, "_detach_lidar_preview", new=AsyncMock()),
              patch("lidar_mapping._estimate_pair",
                    return_value=PlanarPosePreview(((0., -.81, 0., 0.),))) as full):
            self.manager._submit(self.manager._auto_correct_relative_position(state)).result(2)
        full.assert_not_called()
        self.assertEqual(self.manager.ground_alignment[1]["follower"], (0., -1., 0., 0.))

    def test_idle_fit_is_composed_with_the_leaders_saved_map_pose(self):
        ids = ["reference", "follower"]
        heading = math.pi / 2
        self.manager.set_ground_alignment(
            "other", {"reference": (2., 3., .5, heading), "follower": (3., 3., .5, heading)},
            dict.fromkeys(ids, "odom"))
        startup = self.manager.start_manual_relative_position_hold(ids, "reference")
        self._wait_for_subscriptions()
        for rid in ids:
            self._publish_pose(rid)
        startup.result(2)
        state = self.manager._manual_hold_state

        async def attach(rid, callback):
            callback(np.array([[1., 2., .4]]),
                     SimpleNamespace(frame_id="odom", robot_center=(0., 0., .3)))

        preview = PlanarPosePreview(((0., -1.08, 0., 0.),), reason="recent_structure",
                                    reciprocal=True)
        with (patch.multiple("backend", _AUTO_CORRECTION_MIN_FRAMES=1,
                             _AUTO_CORRECTION_MIN_POINTS=1),
              patch.object(self.manager, "_attach_lidar_preview", side_effect=attach),
              patch.object(self.manager, "_detach_lidar_preview", new=AsyncMock()),
              patch("lidar_mapping.estimate_planar_preview", return_value=preview)):
            for _ in range(2):
                self.manager._submit(self.manager._auto_correct_relative_position(state)).result(2)
        np.testing.assert_allclose(self.manager.ground_alignment[1]["follower"],
                                   (3.08, 3., .5, heading))

    def test_manual_sport_action_stops_hold_then_sends_command(self):
        for robot in self.robots.values():
            robot.conn.datachannel.pub_sub.publish_request_new = AsyncMock(
                return_value={"data": {"header": {"status": {"code": 0}}}})
        self._start_idle_calibrated_hold()
        self.assertIn("manual", self.manager._relative_position_hold_robots)

        self.manager.send_sport_cmd(
            ["reference", "follower"], SPORT_CMD["StopMove"])
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            if (not self.manager._relative_position_hold_robots.get("manual")
                    and all(robot.conn.datachannel.pub_sub.publish_request_new.await_count >= 1
                            for robot in self.robots.values())):
                break
            time.sleep(0.02)

        self.assertNotIn("manual", self.manager._relative_position_hold_robots)
        for robot in self.robots.values():
            robot.conn.datachannel.pub_sub.publish_request_new.assert_awaited()

    def test_calibrated_multi_robot_hold_propagates_input_and_stops_group(self):
        self.manager.set_ground_alignment(
            "reference",
            {"reference": (0.0, 0.0, 0.0, 0.0),
             "follower": (0.0, -1.0, 0.0, 0.0)},
            {"reference": "odom", "follower": "odom"},
        )
        startup = self.manager.start_manual_relative_position_hold(
            ["reference", "follower"], "reference")
        self._wait_for_subscriptions()
        self._publish_pose("reference")
        self._publish_pose("follower")
        self.assertEqual(startup.result(timeout=2), "manual")

        self.manager.update_manual_relative_position_input(
            ["reference", "follower"], 0.0, 0.5, 0.0).result(timeout=1)
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            self._publish_pose("reference")
            self._publish_pose("follower", y=-0.18)
            if self._hold_commands("follower"):
                break
            time.sleep(0.02)

        self.assertGreater(self._hold_commands("reference")[-1]["x"], 0)
        follower_move = self._hold_commands("follower")[-1]
        self.assertGreater(follower_move["x"], 0)
        self.assertGreater(follower_move["y"], 0)

        self.manager.update_manual_relative_position_input(
            ["reference", "follower"], 0.0, 0.0, 0.0).result(timeout=1)
        self.manager.cancel_relative_position_hold("manual").result(timeout=2)
        for robot_id in self.robots:
            self.assertTrue(self._sport_payloads(robot_id, SPORT_CMD["StopMove"]))

    def test_manual_hold_requires_current_calibration_for_all_selected_robots(self):
        self.manager.set_ground_alignment(
            "reference", {"reference": (0, 0, 0, 0)}, {"reference": "odom"})
        with self.assertRaisesRegex(RuntimeError, "校准"):
            self.manager.start_manual_relative_position_hold(
                ["reference", "follower"], "reference").result(timeout=1)

    def test_drive_counts_only_submitted_nonzero_samples_per_robot(self):
        self._start_idle_calibrated_hold()
        state = self.manager._manual_hold_state
        ids = state["robot_ids"]
        self.assertEqual(state["drive_packets"], dict.fromkeys(ids, 0))
        self.manager.update_manual_relative_position_input(ids, 0., -.1, 0.).result(1)
        self.assertTrue(self._publish_until(lambda: min(state["drive_packets"].values()) >= 2))
        self.manager.update_manual_relative_position_input(ids, 0., 0., 0.).result(1)
        for rid in ids:
            commands = self._hold_commands(rid)
            self.assertAlmostEqual(commands[0]["x"], -.06)
            self.assertEqual(commands[-1], dict(x=0., y=0., z=0.))
            self.assertEqual(state["drive_packets"][rid], len(commands) - 1)

    def test_rejected_drive_does_not_increment_and_stops_both(self):
        self._start_idle_calibrated_hold()
        state = self.manager._manual_hold_state
        follower = state["pubs"]["follower"]
        submit = follower.publish_without_callback

        def reject_nonzero(topic, payload, *args):
            if topic == RTC_TOPIC["WIRELESS_CONTROLLER"] and payload["ly"]:
                return False
            return submit(topic, payload, *args)

        with patch.object(follower, "publish_without_callback", side_effect=reject_nonzero):
            self.manager.update_manual_relative_position_input(state["robot_ids"], 0., -.1, 0.).result(1)
            self._wait_for_hold_stop()
        self.assertEqual(state["drive_packets"], {"reference": 1, "follower": 0})
        for rid in state["robot_ids"]:
            self.assertEqual(self._hold_commands(rid)[-1], dict(x=0., y=0., z=0.))
            self.assertTrue(self._sport_payloads(rid, SPORT_CMD["StopMove"]))

    def test_layout_motion_does_not_count_as_a_drive_submission(self):
        self._start_idle_calibrated_hold()
        state = self.manager._manual_hold_state
        self.manager.start_manual_formation(
            state["robot_ids"], layout={"reference": (0, 0, 0), "follower": (0, -1.1, 0)},
        ).result(1)
        self.assertTrue(self._publish_until(
            lambda: any(abs(cmd["y"]) > 0 for cmd in self._hold_commands("follower"))))
        self.assertEqual(state["drive_packets"], {"reference": 0, "follower": 0})

    def test_channel_closing_during_drive_stops_peer_without_counting_drop(self):
        self._start_idle_calibrated_hold()
        state = self.manager._manual_hold_state
        follower = state["pubs"]["follower"]

        def close_channel(*args):
            follower.channel.readyState = "closed"

        with patch.object(follower, "publish_without_callback", side_effect=close_channel):
            self.manager.update_manual_relative_position_input(state["robot_ids"], 0., -.1, 0.).result(1)
            self._wait_for_hold_stop()
        self.assertEqual(state["drive_packets"], {"reference": 1, "follower": 0})
        self.assertTrue(self._sport_payloads("reference", SPORT_CMD["StopMove"]))

    def _wait_for_hold_stop(self):
        deadline = time.monotonic() + 1
        while self.manager._manual_hold_state is not None and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertIsNone(self.manager._manual_hold_state)

    def test_reference_slows_for_a_lagging_follower_and_resumes_when_it_catches_up(self):
        ids = ["reference", "follower"]
        # Test the normal cruise curve outside the compact row speed limit.
        self.manager.set_ground_alignment(
            "reference", {"reference": (0, 0, 0, 0), "follower": (0, 0.9, 0, 0)},
            dict.fromkeys(ids, "odom"))
        startup = self.manager.start_manual_relative_position_hold(ids)
        self._wait_for_subscriptions()
        for rid in ids:
            self._publish_pose(rid)
        startup.result(timeout=2)

        def drive_at_positions(leader_x, follower_x, throttle=1.0):
            previous_count = len(self._hold_commands("follower"))
            deadline = time.monotonic() + 0.4
            while time.monotonic() < deadline:
                self._publish_pose("reference", x=leader_x)
                self._publish_pose("follower", x=follower_x)
                self.manager.update_manual_relative_position_input(ids, 0, throttle, 0).result(timeout=1)
                follower_commands = self._hold_commands("follower")
                if len(follower_commands) > previous_count:
                    return (self._hold_commands("reference")[-1]["x"],
                            follower_commands[-1]["x"])
                time.sleep(0.01)
            self.fail("manual hold did not publish motion commands")

        default_speed, _ = drive_at_positions(0, 0, throttle=0.6)
        normal, aligned_follower = drive_at_positions(0, 0)
        cruise, catching_up = drive_at_positions(0.09, 0)
        # Normal front-back following lag (up to 0.18 m) must keep the user's
        # selected speed instead of pulsing between slow and full speed.
        front_back_lag, _ = drive_at_positions(0.15, 0)
        slower, correction = drive_at_positions(0.30, 0)
        paused, catch_up = drive_at_positions(0.45, 0)
        resumed, _ = drive_at_positions(0.45, 0.45)
        self.assertAlmostEqual(default_speed, 0.36)
        self.assertAlmostEqual(normal, 0.60)
        self.assertAlmostEqual(aligned_follower, normal)
        self.assertAlmostEqual(cruise, normal)
        self.assertAlmostEqual(front_back_lag, normal)
        # The virtual joystick saturates at full stick; a lagging follower
        # catches up because the leader is slowed, not by exceeding full stick.
        self.assertGreaterEqual(catching_up, cruise)
        self.assertLessEqual(catching_up, 0.75)
        self.assertGreater(normal, slower)
        self.assertGreater(slower, paused)
        self.assertEqual(paused, 0)
        self.assertGreater(correction, slower)
        self.assertGreater(catch_up, 0)
        self.assertAlmostEqual(resumed, normal)

    def test_control_panel_enables_hold_only_for_current_calibrated_multi_selection(self):
        panel = ControlPanel(self.manager, LogPanel())
        self.addCleanup(panel.close)
        ids = ["reference", "follower"]
        panel.on_selection_changed(ids)
        self.assertFalse(panel._manual_hold_check.isEnabled())
        self.manager.set_ground_alignment(
            "reference", {"reference": (0, 0, 0, 0), "follower": (0, 1, 0, 0)},
            dict.fromkeys(ids, "odom"))
        self.assertTrue(panel._manual_hold_check.isEnabled())
        panel.on_selection_changed(ids[:1])
        self.assertTrue(panel._manual_hold_check.isHidden())
        panel.on_selection_changed(ids)
        self.robots["follower"].conn = _FakeRobot("follower")
        self.manager.robot_status_changed.emit("follower", STATUS_CONNECTED, "")
        self.assertFalse(panel._manual_hold_check.isEnabled())

    def test_idle_dropout_waits_without_motion_then_accepts_only_new_input(self):
        ids = ["reference", "follower"]
        self._start_idle_calibrated_hold()
        with patch("backend._PRECISION_TELEMETRY_TIMEOUT", 0.10):
            time.sleep(.24)
            self.assertIn("manual", self.manager._relative_position_hold_tasks)
            self.assertIsNone(self.manager.manual_relative_slots(ids))
            self.assertTrue(self._publish_until(
                lambda: self.manager.manual_relative_slots(ids) is not None))
            self.assertEqual(self._hold_commands("reference"), [])
            self.assertEqual(self._hold_commands("follower"), [])
            self.manager.update_manual_relative_position_input(ids, 0, .2, 0).result(1)
            self.assertTrue(self._publish_until(lambda: bool(self._hold_commands("follower"))))
            self.assertGreater(self._hold_commands("follower")[-1]["x"], 0.)

    def test_cancel_seen_before_cleanup_stops_group_without_connection_failure(self):
        self._start_idle_calibrated_hold()
        ids = ["reference", "follower"]
        failures = []
        self.manager.relative_position_failed.connect(lambda *args: failures.append(args))
        self.manager.update_manual_relative_position_input(ids, 0., .2, 0.).result(1)
        self.assertTrue(self._publish_until(lambda: bool(self._hold_commands("follower"))))
        # The public cancel revokes the intent synchronously. A control tick
        # can see that revocation before the queued cleanup coroutine runs.
        self.manager._motion.intent(("hold", "manual"), revoke=True)
        deadline = time.monotonic() + 1
        while self.manager._manual_hold_state is not None and time.monotonic() < deadline:
            time.sleep(.01)
        self.app.processEvents()
        self.assertIsNone(self.manager._manual_hold_state)
        for rid in ids:
            self.assertTrue(self._sport_payloads(rid, SPORT_CMD["StopMove"]))
        self.assertEqual(failures, [])

    def test_manual_drive_stops_both_dogs_if_the_row_closes_in(self):
        self._start_idle_calibrated_hold()
        ids = ["reference", "follower"]
        self.manager.update_manual_relative_position_input(ids, 0., .2, 0.).result(1)
        self.assertTrue(self._publish_until(lambda: bool(self._hold_commands("follower"))))
        self._publish_pose("follower", y=.44)  # gap decreased from 1 m to 56 cm
        deadline = time.monotonic() + .25
        while self.manager._manual_hold_state is not None and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertIsNone(self.manager._manual_hold_state)
        for rid in ids:
            self.assertEqual(self._hold_commands(rid)[-1], dict(x=0., y=0., z=0.))
            self.assertTrue(self._sport_payloads(rid, SPORT_CMD["StopMove"]))

    def test_idle_dropout_does_not_accept_position_jump(self):
        self._start_idle_calibrated_hold()
        with patch("backend._PRECISION_TELEMETRY_TIMEOUT", .10):
            time.sleep(.24)
            self.assertIn("manual", self.manager._relative_position_hold_tasks)
            self._publish_pose("reference")
            self._publish_pose("follower", y=.3)
            time.sleep(.14)
            self.assertNotIn("manual", self.manager._relative_position_hold_tasks)
            self.assertEqual(self._hold_commands("follower"), [])

    def test_missing_follower_pose_stops_entire_group_with_input_still_active(self):
        ids = ["reference", "follower"]
        self.manager.set_ground_alignment(
            "reference", {"reference": (0, 0, 0, 0), "follower": (0, 1, 0, 0)},
            dict.fromkeys(ids, "odom"))
        startup = self.manager.start_manual_relative_position_hold(ids)
        self._wait_for_subscriptions()
        for rid in ids:
            self._publish_pose(rid)
        startup.result(timeout=2)
        deadline = time.monotonic() + 1.5
        pub = self.robots["reference"].conn.datachannel.pub_sub
        topic = RTC_TOPIC["LIDAR_LOCALIZATION_ODOM"]
        while time.monotonic() < deadline:
            # An unsubscribed mock transport must stop delivering samples, just
            # as the real transport does when the feedback-loss path completes.
            callback = pub.subscriptions.get(topic)
            if callback is not None:
                callback({"header": {"frame_id": "odom"}, "pose": {"pose": {
                    "position": {"x": 0., "y": 0., "z": 0.},
                    "orientation": {"x": 0., "y": 0., "z": 0., "w": 1.},
                }}})
            self.manager.update_manual_relative_position_input(ids, 0.0, 0.5, 0.0).result(timeout=1)
            if topic not in pub.subscriptions:
                break
            time.sleep(0.025)
        self.assertNotIn("manual", self.manager._relative_position_hold_tasks)
        for rid in ids:
            self.assertNotIn(topic, self.robots[rid].conn.datachannel.pub_sub.subscriptions)
            self.assertTrue(self._hold_commands(rid))
            self.assertTrue(self._sport_payloads(rid, SPORT_CMD["StopMove"]))
        self.assertFalse(self._sport_payloads("reference", SPORT_CMD["Damp"]))


if __name__ == "__main__":
    unittest.main()
