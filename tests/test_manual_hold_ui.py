import os
import unittest
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt6.QtWidgets import QApplication, QDialog, QMessageBox

with patch("logging.handlers.RotatingFileHandler",
           return_value=__import__("logging").NullHandler()):
    from backend import ROBOT_TYPE_GO2, STATUS_CONNECTED, RobotInfo, RobotManager
    from main_window import ControlPanel, LogPanel

from test_relative_position_backend import _FakeRobot
from formation_layout import FormationSlot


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

    def test_formation_dialog_receives_current_manual_hold_slots(self):
        self.manager.set_ground_alignment("reference", self.transforms, self.frames)
        current = {"reference": object(), "follower": object()}
        fake_dialog = SimpleNamespace(
            exec=lambda: QDialog.DialogCode.Rejected)

        with patch.object(self.manager, "manual_relative_slots",
                          return_value=current) as slots, \
                patch("main_window.FormationLayoutDialog",
                      return_value=fake_dialog) as dialog:
            self.panel._open_formation_layout_dialog()

        slots.assert_called_once_with(self.ids)
        self.assertIs(dialog.call_args.kwargs["current_slots"], current)

    def test_formation_buttons_are_available_before_calibration(self):
        self.assertFalse(self.panel._manual_hold_check.isEnabled())
        self.assertTrue(self.panel._formation_layout_btn.isEnabled())
        self.assertTrue(self.panel._auto_straighten_btn.isEnabled())

    def test_auto_straighten_without_calibration_opens_calibration_then_continues(self):
        with patch.object(self.panel, "_open_mapping_dialog") as open_map, \
                patch.object(self.panel, "_start_manual_formation") as start, \
                patch("main_window.QMessageBox.question",
                      return_value=QMessageBox.StandardButton.Yes):
            self.panel._auto_straighten()
            open_map.assert_called_once()
            self.assertEqual(self.panel._pending_formation, "straighten")
            self.assertFalse(self.panel._manual_hold_check.isChecked())

            self.manager.set_ground_alignment(
                "reference", self.transforms, self.frames)
            self.panel._on_ground_alignment_confirmed(
                "reference", None, self.transforms, self.frames)
            start.assert_called_once_with(straighten=True)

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
                                      disable_avoidance=False)
        hold.assert_not_called()
        self.assertIs(self.panel._manual_hold_future, startup)
        startup.set_result("manual")

    def test_close_layout_temporarily_disables_avoidance(self):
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
                                      disable_avoidance=True)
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
