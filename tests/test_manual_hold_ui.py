import os
import time
import unittest
from concurrent.futures import Future
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt6.QtWidgets import QApplication, QDialog, QMessageBox

with patch("logging.handlers.RotatingFileHandler",
           return_value=__import__("logging").NullHandler()):
    from backend import (
        ROBOT_TYPE_GO2, RTC_TOPIC, STATUS_CONNECTED, LocalAdjustmentRequest, RobotInfo, RobotManager,
    )
    from main_window import ControlPanel, LogPanel

from test_relative_position_backend import _FakeRobot
from formation_layout import FormationSlot
from formation_dialog import FormationLayoutDialog, LocalAdjustmentDialog
from go2_avoidance import AvoidanceState
from go2_simulator import SimulatedPair


class ManualHoldUiTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.manager = RobotManager()
        self.addCleanup(self.manager._thread.join, timeout=3)
        self.addCleanup(self.manager.shutdown)
        self.ids = ["reference", "follower"]
        for rid in self.ids:
            robot = RobotInfo(rid, rid, ROBOT_TYPE_GO2)
            robot.status = STATUS_CONNECTED
            robot.conn = _FakeRobot(rid)
            self.manager.robots[rid] = robot
        self.panel = ControlPanel(self.manager, LogPanel())
        self.addCleanup(self.panel.close)
        self.panel.on_selection_changed(self.ids)
        self.transforms = {"reference": (0, 0, 0, 0), "follower": (0, 1, 0, 0)}
        self.frames = dict.fromkeys(self.ids, "odom")

    def test_confirmed_calibration_enables_hold_after_clearing_old_input(self):
        movement_panel = self.panel.get_active_panel()
        movement_panel.key_press("forward")
        self.assertGreater(self.panel._ly, 0)
        context = self.panel._input_context
        startup = Future()

        def start_hold(ids):
            self.assertEqual(ids, self.ids)
            self.assertEqual((self.panel._lx, self.panel._ly, self.panel._rx, self.panel._ry),
                             (0.0, 0.0, 0.0, 0.0))
            self.assertFalse(movement_panel._held)
            send.assert_called_once_with(self.ids, 0.0, 0.0, 0.0, 0.0, context=context)
            return startup

        with patch.object(self.manager, "send_joystick") as send, \
                patch.object(self.manager, "start_manual_relative_position_hold",
                             side_effect=start_hold) as start:
            self.manager.set_ground_alignment("reference", self.transforms, self.frames)
            self.panel._on_ground_alignment_confirmed(
                "reference", None, self.transforms, self.frames)
            self.assertTrue(self.panel._manual_hold_check.isChecked())
            start.assert_called_once_with(self.ids)
            self.panel._manual_hold_check.setChecked(False)
            self.panel._on_joystick_changed(0.0, 0.5, 0.0, 0.0)
            self.panel._tick_joystick()
            send.assert_called_with(self.ids, 0.0, 0.5, 0.0, 0.0, context=self.panel._input_context)

    def test_deselect_sends_zero_to_previously_controlled_devices(self):
        self.panel.get_active_panel().key_press("forward")
        self.assertGreater(self.panel._ly, 0)
        context = self.panel._input_context
        with patch.object(self.manager, "send_joystick") as send:
            self.panel.on_selection_changed([])
        send.assert_called_once_with(self.ids, 0.0, 0.0, 0.0, 0.0, context=context)
        self.assertEqual(self.panel._ly, 0.0)

    def test_disabling_avoidance_keeps_the_original_relative_target(self):
        pair = SimulatedPair(self.manager)
        self.addCleanup(pair.stop)
        ids = [robot.id for robot in pair.robots]
        self.panel.on_selection_changed(ids)
        self.manager.set_ground_alignment(
            pair.leader.id, {r.id: (*r.origin, 0., 0.) for r in pair.robots}, dict.fromkeys(ids, "odom"))

        def wait_for(condition):
            deadline = time.monotonic() + 2.
            while time.monotonic() < deadline:
                self.app.processEvents()
                if condition():
                    return
                time.sleep(.01)
            self.fail(self.panel._manual_hold_status.text())

        def ready():
            return self.manager._manual_hold_state is not None and self.panel._manual_hold_future is None

        def forward_offset():
            return pair.follower.x - pair.leader.x

        wait_for(lambda: all(self.manager.avoidance_state(r).verified_on for r in ids))
        self.panel._manual_hold_check.click()
        wait_for(ready)
        hold = self.manager._manual_hold_state
        original = forward_offset()
        # A lag present at switch-off must not be adopted as the new target.
        pair.follower.x -= .12
        wait_for(lambda: self.manager.manual_relative_slots(ids)[pair.follower.id].forward_m < original - .11)
        with patch("go2_safety_panel.QMessageBox.question", return_value=QMessageBox.StandardButton.Yes):
            self.panel._safety_panel.disable_button.click()
        wait_for(lambda: all(self.manager.avoidance_state(r).actual is False for r in ids))
        self.assertFalse(any(r.sticks() for r in pair.robots))
        movement = self.panel.get_active_panel()
        movement.key_press("forward")
        try:
            wait_for(lambda: pair.leader.x > .01 and forward_offset() > original - .115)
        finally:
            movement.key_release("forward")
        wait_for(lambda: all(r.sticks() and not any(r.sticks()[-1].values()) for r in pair.robots))
        self.assertIs(self.manager._manual_hold_state, hold)
        self.assertTrue(self.panel._manual_hold_check.isChecked())
        self.assertFalse(any(r.avoidance for r in pair.robots))

        # Starting a fresh hold with both switches already off also works.
        self.panel._manual_hold_check.click()
        wait_for(lambda: self.manager._manual_hold_state is None)
        self.panel._manual_hold_check.click()
        wait_for(ready)
        restarted = self.manager._manual_hold_state
        movement.key_press("back")
        try:
            wait_for(lambda: all(r.sticks()[-1]["ly"] < 0. for r in pair.robots))
        finally:
            movement.key_release("back")
        wait_for(lambda: all(not any(r.sticks()[-1].values()) for r in pair.robots))
        self.assertIs(self.manager._manual_hold_state, restarted)
        self.assertFalse(any(r.avoidance for r in pair.robots))

    def test_direct_short_tap_sends_press_and_release_before_the_next_timer(self):
        movement = self.panel.get_active_panel()
        with patch.object(self.manager, "send_joystick") as send:
            movement.key_press("forward")
            movement._emit_values()  # a repeat does not start a new gesture
            movement.key_release("forward")
            self.assertEqual([call.args[2] for call in send.call_args_list], [.6, 0.])
            self.assertIs(send.call_args_list[0].kwargs["context"], send.call_args_list[1].kwargs["context"])
            self.panel._tick_joystick()
            self.assertEqual(send.call_args.args[2], 0.)

    def test_only_a_fresh_press_after_handshake_can_cross_first_hold_timer(self):
        self._checked_hold()
        movement = self.panel.get_active_panel()
        with patch.object(self.manager, "update_manual_relative_position_input") as update:
            for ready in (False, True):
                update.reset_mock()
                startup = self.panel._manual_hold_future = Future()
                if ready:
                    startup.set_result("manual")
                movement.key_press("forward")
                if not ready:
                    startup.set_result("manual")
                self.panel._tick_joystick()
                self.assertEqual(any(c.args[2] > 0 for c in update.call_args_list), ready)
                movement.key_release("forward")

    def test_held_key_timer_cannot_reauthorize_after_reconnect(self):
        movement = self.panel.get_active_panel()
        movement.key_press("forward")
        self.manager.robots["reference"].conn = _FakeRobot("reference")
        with patch.object(self.manager, "send_joystick") as send:
            movement._emit_values()  # repeat from the button's own timer, not a new press
            self.panel._tick_joystick()
            self.assertFalse(any(any(call.args[1:]) for call in send.call_args_list))
            self.assertFalse(movement._held)
            movement.key_press("forward")
            self.panel._tick_joystick()
            self.assertGreater(send.call_args.args[2], 0)
            self.assertTrue(self.manager.motion_context_current(send.call_args.kwargs["context"]))

    def test_movement_buttons_keep_full_height_and_do_not_overlap_in_a_short_window(self):
        self.panel.resize(1000, 500)
        self.panel.show()
        self.app.processEvents()
        movement = self.panel._mvpanel_go2
        self.assertGreaterEqual(movement.height(), movement.minimumSizeHint().height())
        self.assertLessEqual(
            movement._btn_fwd.geometry().bottom(),
            movement._btn_stop.geometry().top(),
        )
        self.assertLessEqual(
            movement._btn_stop.geometry().bottom(),
            movement._btn_back.geometry().top(),
        )
        self.assertLessEqual(
            movement._btn_back.geometry().bottom(), movement.height(),
        )

    def _checked_hold(self, reference="reference"):
        self.manager.set_ground_alignment("reference", self.transforms, self.frames)
        self.panel._manual_hold_check.blockSignals(True)
        self.panel._manual_hold_check.setChecked(True)
        self.panel._manual_hold_check.blockSignals(False)
        return dict(robot_ids=self.ids, reference_id=reference, moving=False, formation_spec=None)

    def test_formation_editor_uses_active_reference_and_keeps_existing_hold_on_cancel(self):
        hold = self._checked_hold("follower")
        current = {"reference": FormationSlot(.07, -.70, -4.), "follower": FormationSlot(0., 0., 0.)}
        with (patch.object(self.manager, "_manual_hold_state", hold),
              patch.object(self.manager, "manual_relative_slots", return_value=current) as slots,
              patch("main_window.FormationLayoutDialog") as dialog,
              patch.object(self.manager, "cancel_relative_position_hold") as cancel):
            dialog.return_value.exec.return_value = QDialog.DialogCode.Rejected
            self.panel._open_formation_layout_dialog()
            slots.assert_called_once_with(self.ids, "follower")
            self.assertEqual(dialog.call_args.args[2], "follower")
            self.assertIs(dialog.call_args.kwargs["current_slots"], current)
            cancel.assert_not_called()
            self.assertTrue(self.panel._manual_hold_check.isChecked())

    def test_layout_reads_live_positions_before_preview_and_releases_temporary_hold_on_cancel(self):
        self.manager.set_ground_alignment("reference", self.transforms, self.frames)
        startup = Future()
        hold = dict(robot_ids=self.ids, reference_id="reference", moving=False, formation_spec=None)
        current = {"reference": FormationSlot(0., 0., 0.), "follower": FormationSlot(-.07, .70, 4.)}
        with (patch.object(self.manager, "start_manual_relative_position_hold", return_value=startup) as read,
              patch.object(self.manager, "start_manual_formation") as move,
              patch.object(self.manager, "cancel_relative_position_hold") as cancel,
              patch.object(self.manager, "manual_relative_slots", return_value=current),
              patch("main_window.FormationLayoutDialog") as dialog):
            self.panel._open_formation_layout_dialog()
            self.panel._tick_joystick()
            read.assert_called_once_with(self.ids)
            dialog.assert_not_called()
            startup.set_result("manual")
            dialog.return_value.exec.return_value = QDialog.DialogCode.Rejected
            with patch.object(self.manager, "_manual_hold_state", hold):
                self.panel._tick_joystick()
            self.assertIs(dialog.call_args.kwargs["current_slots"], current)
            cancel.assert_called_once_with("manual")
            move.assert_not_called()
            self.assertFalse(self.panel._manual_hold_check.isChecked())

    def test_first_layout_uses_telemetry_on_fake_transports_and_cancel_is_motionless(self):
        self.transforms["follower"] = (-.07, .52, 0., 0.)
        self.manager.set_ground_alignment("reference", self.transforms, self.frames)
        self.panel._open_formation_layout_dialog()
        startup = self.panel._manual_hold_future
        topic = RTC_TOPIC["LIDAR_LOCALIZATION_ODOM"]
        pubs = [self.manager.get_robot(rid).conn.datachannel.pub_sub for rid in self.ids]
        until = time.monotonic() + 2
        while not startup.done() and time.monotonic() < until:
            for pub in pubs:
                callback = pub.subscriptions.get(topic)
                if callback:
                    callback({"header": {"frame_id": "odom"}, "pose": {"pose": {
                        "position": {"x": 0., "y": 0., "z": 0.},
                        "orientation": {"x": 0., "y": 0., "z": 0., "w": 1.}}}})
            time.sleep(.01)
        self.assertEqual(startup.result(timeout=.5), "manual")
        requested_left = []
        def inspect(editor):
            requested_left.append(editor._left_boxes["follower"].value())
            return QDialog.DialogCode.Rejected
        with patch.object(FormationLayoutDialog, "exec", inspect):
            self.panel._tick_joystick()
        self.assertEqual(requested_left, [52])
        self.assertFalse(self.panel._manual_hold_check.isChecked())
        until = time.monotonic() + 1
        while self.manager._manual_hold_state is not None and time.monotonic() < until:
            time.sleep(.01)
        self.assertIsNone(self.manager._manual_hold_state)
        for pub in pubs:
            self.assertFalse(any(topic in (RTC_TOPIC["WIRELESS_CONTROLLER"], RTC_TOPIC["SPORT_MOD"])
                                 for topic, *_ in pub.published))

    def test_layout_startup_abort_does_not_open_editor_or_drive(self):
        self.manager.set_ground_alignment("reference", self.transforms, self.frames)
        with (patch.object(self.manager, "start_manual_relative_position_hold") as read,
              patch.object(self.manager, "start_manual_formation") as move,
              patch.object(self.manager, "cancel_relative_position_hold"),
              patch("main_window.FormationLayoutDialog") as dialog):
            for failure in ("stop", "missing", "error"):
                startup = read.return_value = Future()
                self.panel._open_formation_layout_dialog()
                if failure == "stop":
                    self.panel._stop_manual_hold_or_formation()
                if failure == "error":
                    startup.set_exception(RuntimeError("no pose"))
                else:
                    startup.set_result("manual")
                self.panel._tick_joystick()
                self.assertIsNone(self.panel._layout_startup)
                self.assertFalse(self.panel._manual_hold_check.isChecked())
            dialog.assert_not_called()
            move.assert_not_called()

    def test_layout_must_still_match_when_editor_returns(self):
        hold = self._checked_hold()
        current = {"reference": FormationSlot(0., 0., 0.), "follower": FormationSlot(-.07, .70, 4.)}
        changed = dict(current, follower=FormationSlot(-.07, -.70, 4.))
        layout = dict(current, follower=FormationSlot(0., .80, 0.))
        with (patch.object(self.manager, "_manual_hold_state", hold),
              patch.object(self.manager, "manual_relative_slots") as slots,
              patch.object(self.manager, "start_manual_formation", return_value=Future()) as move,
              patch("main_window.FormationLayoutDialog") as dialog):
            dialog.return_value.exec.return_value = QDialog.DialogCode.Accepted
            dialog.return_value.mode = "layout"
            dialog.return_value.layout = layout
            for update in (None, changed):
                slots.side_effect = [current, update]
                self.panel._open_formation_layout_dialog()
                move.assert_not_called()
            slots.side_effect = [current, current]
            self.panel._open_formation_layout_dialog()
            move.assert_called_once_with(self.ids, layout=layout, straighten=False,
                                         disable_avoidance=False, prompt_local=True)

    def test_column_preview_is_forwarded_only_for_a_still_eligible_pair(self):
        hold = self._checked_hold()
        start = FormationSlot(.0644, -.6682, 1.735)
        current = {"reference": FormationSlot(0., 0., 0.), "follower": start}
        layout = dict(current, follower=FormationSlot(.80, 0., 0.))
        with (patch.object(self.manager, "_manual_hold_state", hold),
              patch.object(self.manager, "manual_relative_slots") as slots,
              patch.object(self.manager, "start_manual_formation", return_value=Future()) as move,
              patch("main_window.FormationLayoutDialog") as dialog):
            dialog.return_value.exec.return_value = QDialog.DialogCode.Accepted
            dialog.return_value.mode = "layout"
            dialog.return_value.layout = layout
            # Both readings are within the general 3° freshness check, but
            # the new heading is outside the 15° close-row envelope.
            near_limit = FormationSlot(.06, -.67, 14.)
            dialog.return_value.column_start = near_limit
            slots.side_effect = [dict(current, follower=near_limit),
                                 dict(current, follower=FormationSlot(.06, -.67, 16.))]
            self.panel._open_formation_layout_dialog()
            move.assert_not_called()
            dialog.return_value.column_start = start
            slots.side_effect = [current, current]
            self.panel._open_formation_layout_dialog()
            move.assert_called_once_with(self.ids, layout=layout, straighten=False,
                                         disable_avoidance=False, column_start=start, prompt_local=True)

    def test_released_stick_does_not_keep_braking_a_new_formation(self):
        hold = self._checked_hold()
        movement = self.panel.get_active_panel()
        ready = Future()
        ready.set_result("manual")
        with (patch.object(self.manager, "_manual_hold_state", hold),
              patch.object(self.manager, "update_manual_relative_position_input") as send,
              patch.object(self.manager, "start_manual_formation", return_value=ready)):
            movement.key_press("forward")
            movement.key_release("forward")
            self.assertTrue(send.called)
            self.assertTrue(self.panel._start_manual_formation(straighten=True))
            send.reset_mock()
            for _ in range(3):
                self.panel._tick_joystick()
            movement.key_release("forward")  # late physical key-up after release_all()
            send.assert_not_called()

    def test_short_manual_tap_revokes_formation_before_the_joystick_timer(self):
        hold = self._checked_hold()
        hold["formation_spec"] = {"mode": "layout", "column_start": FormationSlot(0., .67, 0.)}
        movement = self.panel.get_active_panel()
        with (patch.object(self.manager, "_manual_hold_state", hold),
              patch.object(self.manager, "cancel_manual_formation") as cancel,
              patch.object(self.manager, "update_manual_relative_position_input")):
            movement.key_press("forward")
            movement.key_release("forward")
            cancel.assert_called_once_with(self.ids)

    def test_confirmation_applies_only_to_the_same_hold_and_request(self):
        hold = self._checked_hold()
        readings = (AvoidanceState(False, False, "verified"),
                    AvoidanceState(False, None, "error", timed_out=True))
        with patch.object(self.manager, "_manual_hold_state", hold):
            for accept, replace in ((False, False), (True, True), (True, False)):
                request = LocalAdjustmentRequest(tuple(self.ids), "reference", FormationSlot(0., -.77, 6.),
                                                 FormationSlot(0., -.77, 0.), True, readings)
                hold["pending_local_adjustment"] = request
                self.manager.local_adjustment_requested.emit(request)
                self.app.processEvents()
                dialog = self.app.activeModalWidget()
                self.assertIsInstance(dialog, LocalAdjustmentDialog)
                self.assertFalse(request.decision.done())
                if replace:
                    hold.pop("pending_local_adjustment")
                (dialog._confirm_btn if accept else dialog._cancel_btn).click()
                self.assertIs(request.decision.result(1), accept and not replace)
                self.app.processEvents()

    def test_only_local_explicit_adjustments_can_open_a_confirmation(self):
        hold = self._checked_hold()
        readings = {"reference": AvoidanceState(False, False, "verified"),
                    "follower": AvoidanceState(False, None, "error", timed_out=True)}
        with (patch.object(self.manager, "_manual_hold_state", hold),
              patch.object(self.manager, "avoidance_state", side_effect=readings.__getitem__),
              patch.object(self.manager, "start_manual_formation", return_value=Future()) as start):
            self.assertTrue(self.panel._start_manual_formation(straighten=True))
            self.assertTrue(start.call_args.kwargs["prompt_local"])
            start.return_value.set_result("manual")
            self.assertTrue(self.panel._start_manual_formation(layout={}, column_start=FormationSlot(0., .67, 0.)))
            self.assertTrue(start.call_args.kwargs["prompt_local"])
            self.assertTrue(self.panel._start_manual_formation(layout={}, prompt_local=False))
            self.assertIs(start.call_args.kwargs["prompt_local"], False)

    def test_editor_losing_hold_does_not_start_or_cancel_the_new_session(self):
        hold = self._checked_hold()
        current = {"reference": FormationSlot(0., 0., 0.), "follower": FormationSlot(-.07, .70, 4.)}
        def replace_hold():
            self.manager._manual_hold_state = dict(hold)
            return QDialog.DialogCode.Accepted
        with (patch.object(self.manager, "_manual_hold_state", hold),
              patch.object(self.manager, "manual_relative_slots", return_value=current),
              patch.object(self.manager, "cancel_relative_position_hold") as cancel,
              patch.object(self.manager, "start_manual_formation") as move,
              patch("main_window.FormationLayoutDialog") as dialog):
            dialog.return_value.exec.side_effect = replace_hold
            self.panel._edit_current_formation(temporary=True)
            cancel.assert_not_called()
            move.assert_not_called()

    def test_confirmation_cannot_authorize_a_reconnected_robot(self):
        self.manager.set_ground_alignment("reference", self.transforms, self.frames)
        def reconnect(*args):
            self.manager.robots["follower"].conn = _FakeRobot("follower")
            return QMessageBox.StandardButton.Yes
        with (patch.object(self.manager, "avoidance_state", return_value=AvoidanceState(True, True, "verified")),
              patch("main_window.QMessageBox.question", side_effect=reconnect),
              patch.object(self.panel, "_start_manual_formation") as start,
              patch.object(self.panel, "_open_mapping_dialog") as open_map):
            self.panel._auto_straighten()
            start.assert_not_called()
            open_map.assert_not_called()
            self.assertIsNone(self.panel._pending_formation)

    def test_emergency_stop_clears_pending_alignment_and_dance_resume(self):
        self.panel._pending_formation = "straighten"
        self.panel._pending_dance_resume = {"ids": self.ids}
        self.panel._dance_resume_timer.start(5000)
        with patch.object(self.manager, "emergency_stop_go2") as stop:
            self.panel._on_emergency_stop()
            stop.assert_called_once_with(self.ids)
        self.assertIsNone(self.panel._pending_formation)
        self.assertIsNone(self.panel._pending_dance_resume)
        self.assertFalse(self.panel._dance_resume_timer.isActive())

    def test_formation_buttons_are_available_before_calibration(self):
        self.assertFalse(self.panel._manual_hold_check.isEnabled())
        self.assertTrue(self.panel._formation_layout_btn.isEnabled())
        self.assertTrue(self.panel._auto_straighten_btn.isEnabled())

    def test_auto_straighten_without_calibration_opens_calibration_then_continues(self):
        with patch.object(self.panel, "_open_mapping_dialog") as open_map, \
                patch.object(self.panel, "_start_manual_formation") as start, \
                patch("main_window.QMessageBox.question") as question:
            self.panel._auto_straighten()
            open_map.assert_called_once()
            self.assertEqual(self.panel._pending_formation, "review_straighten")
            self.assertFalse(self.panel._manual_hold_check.isChecked())

            self.manager.set_ground_alignment(
                "reference", self.transforms, self.frames)
            self.panel._on_ground_alignment_confirmed(
                "reference", None, self.transforms, self.frames)
            start.assert_called_once_with(straighten=True, prompt_local=True)
            question.assert_not_called()

    def test_layout_without_calibration_opens_calibration_then_layout_editor(self):
        open_layout = self.panel._open_formation_layout_dialog
        with patch.object(self.panel, "_open_mapping_dialog") as open_map:
            open_layout()
            open_map.assert_called_once()
            self.assertEqual(self.panel._pending_formation, "layout")

            self.manager.set_ground_alignment(
                "reference", self.transforms, self.frames)
            with patch.object(self.panel, "_open_formation_layout_dialog") as reopen:
                self.panel._on_ground_alignment_confirmed(
                    "reference", None, self.transforms, self.frames)
                reopen.assert_called_once_with()

    def test_closing_calibration_dialog_clears_pending_formation(self):
        self.panel._pending_formation = "straighten"
        self.panel._on_mapping_dialog_finished(0)
        self.assertIsNone(self.panel._pending_formation)

    def test_auto_formation_starts_hold_without_a_second_hold_request(self):
        self.manager.set_ground_alignment("reference", self.transforms, self.frames)
        startup = Future()
        with patch.object(self.manager, "start_manual_formation",
                          return_value=startup) as start, \
                patch.object(self.manager, "start_manual_relative_position_hold") as hold:
            self.assertFalse(self.panel._manual_hold_check.isChecked())
            self.panel._start_manual_formation(straighten=True)

        self.assertTrue(self.panel._manual_hold_check.isChecked())
        start.assert_called_once_with(self.ids, layout=None, straighten=True,
                                      disable_avoidance=False, prompt_local=True)
        hold.assert_not_called()
        self.assertIs(self.panel._manual_hold_future, startup)
        startup.set_result("manual")

    def test_close_layout_leaves_avoidance_enabled(self):
        self.manager.set_ground_alignment("reference", self.transforms, self.frames)
        layout = {
            "reference": FormationSlot(0.0, 0.0, 0.0),
            "follower": FormationSlot(0.0, 0.8, 0.0),
        }
        startup = Future()
        with patch.object(self.manager, "start_manual_formation",
                          return_value=startup) as start:
            self.panel._start_manual_formation(layout=layout)
        start.assert_called_once_with(self.ids, layout=layout, straighten=False,
                                      disable_avoidance=False, prompt_local=True)
        startup.set_result("manual")

    def test_dance_action_restores_pre_dance_formation_after_pause(self):
        self.manager.set_ground_alignment("reference", self.transforms, self.frames)
        self.panel._manual_hold_check.blockSignals(True)
        self.panel._manual_hold_check.setChecked(True)
        self.panel._manual_hold_check.blockSignals(False)
        slots = {
            "reference": FormationSlot(0.0, 0.0, 0.0),
            "follower": FormationSlot(0.0, 0.8, 0.0),
        }
        with patch.object(self.manager, "manual_relative_slots", return_value=slots) as slots_mock, \
                patch.object(self.manager, "can_hold_manual_relative_position",
                             return_value=True), \
                patch.object(self.panel, "_start_manual_formation") as start:
            self.panel._on_go2_action_requested(1022, "舞蹈1")
            self.assertIsNotNone(self.panel._pending_dance_resume)
            self.assertTrue(self.panel._dance_resume_timer.isActive())
            self.panel._dance_resume_timer.stop()
            # Simulate the displacement caused by the dance: the post-dance
            # slots differ, but auto-return must still use the pre-dance ones.
            slots_mock.return_value = {
                "reference": FormationSlot(0.0, 0.0, 0.0),
                "follower": FormationSlot(0.3, -0.6, 20.0),
            }
            self.panel._manual_hold_check.blockSignals(True)
            self.panel._manual_hold_check.setChecked(False)
            self.panel._manual_hold_check.blockSignals(False)
            self.panel._resume_after_dance()
        start.assert_called_once()
        self.assertEqual(start.call_args.kwargs["layout"], {
            "reference": (0.0, 0.0, 0.0),
            "follower": (0.0, 0.8, 0.0),
        })
        self.assertIsNone(self.panel._pending_dance_resume)

    def test_manual_action_preemption_clears_hold_without_failure_message(self):
        self.panel._manual_hold_check.blockSignals(True)
        self.panel._manual_hold_check.setChecked(True)
        self.panel._manual_hold_check.blockSignals(False)
        self.panel._on_manual_hold_preempted(
            "manual", "已切换到手动动作，保持相对位置和当前队形已退出。")
        self.assertFalse(self.panel._manual_hold_check.isChecked())
        self.assertIn("已切换到手动动作", self.panel._manual_hold_status.text())

    def test_failed_hold_clears_input_before_ordinary_control_resumes(self):
        self.manager.set_ground_alignment("reference", self.transforms, self.frames)
        with patch.object(self.manager, "start_manual_relative_position_hold",
                          return_value=Future()), \
                patch.object(self.manager, "cancel_relative_position_hold") as cancel, \
                patch.object(self.manager, "send_joystick") as send:
            self.panel._manual_hold_check.setChecked(True)
            self.panel.get_active_panel().key_press("forward")
            self.assertGreater(self.panel._ly, 0)
            self.panel._on_manual_hold_failed("manual", "feedback unavailable")
            self.panel._tick_joystick()
        cancel.assert_called_once_with("manual")
        self.assertFalse(self.panel._manual_hold_check.isChecked())
        self.assertEqual(self.panel._ly, 0.0)
        self.assertIn("feedback unavailable", self.panel._manual_hold_status.text())
        send.assert_called_with(self.ids, 0.0, 0.0, 0.0, 0.0, context=self.panel._input_context)
