import math
import os
import unittest
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt6.QtCore import QRect, Qt
from PyQt6.QtTest import QTest
from PyQt6.QtWidgets import QApplication, QDialog, QLabel, QScrollArea

import i18n
from formation_dialog import FormationLayoutDialog, LocalAdjustmentDialog
from formation_layout import PRESET_COLUMN, PRESET_GRID, PRESET_ROW, FormationSlot, plan_column_transition
from go2_avoidance import AvoidanceState


class LocalAdjustmentDialogTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def show_request(self, *, straighten=True, reverse=False, enabled=False, compact=True,
                     column=False, readings=None):
        sign = -1 if reverse else 1
        plan = None
        if column:
            current = FormationSlot(.06440518584 * sign, -.6681892293 * sign, 1.73486)
            target = FormationSlot(.8 * sign, 0., 0.)
            plan = plan_column_transition(current, target)
            self.assertIsNotNone(plan)
        elif not compact and not straighten:
            current = FormationSlot(0., -.9, 12.)
            target = FormationSlot(.9, 0., 0.)
        else:
            current = (FormationSlot(0., -.67, sign * 6.) if straighten else
                       FormationSlot(sign * .08, -.67 + sign * .006, 0.))
            target = FormationSlot(0., -.67, 0.)
        request = SimpleNamespace(
            robot_ids=("f", "r"), reference_id="r", current=current,
            target=target, straighten=straighten, column_plan=plan, compact=compact,
            distance_m=math.hypot(target.forward_m - current.forward_m, target.left_m - current.left_m),
            turn_deg=abs(target.yaw_deg - current.yaw_deg),
            avoidance=readings or (AvoidanceState(False, None, "error", timed_out=True),
                                   AvoidanceState(enabled, enabled, "verified")),
            decision=Future())
        dialog = LocalAdjustmentDialog(request, {"r": "设备甲", "f": "设备乙"})
        self.addCleanup(dialog.close)
        dialog.open()
        self.app.processEvents()
        self.assertTrue(dialog.isVisible())
        self.assertFalse(request.decision.done())
        return dialog, request

    def test_shows_roles_actual_read_back_and_single_adjustment_limits(self):
        dialog, request = self.show_request()
        labels = {label.text(): label for label in dialog.findChildren(QLabel)}
        self.assertIn("仅摆正方向", labels)
        self.assertIn("仅本次有效", labels)
        self.assertEqual(labels["设备甲"].y(), labels["已关闭"].y())
        self.assertEqual(labels["设备乙"].y(), labels["未知（超时）"].y())
        self.assertLess(labels["设备甲"].y(), labels["设备乙"].y())
        text = " ".join(labels)
        for part in ("向右转 6.0°", "朝向偏差 6.0°", "6 cm/s", "5°/s", "不能依赖设备避障", "净空"):
            self.assertIn(part, text)
        self.assertNotIn("已开启", text)
        self.assertTrue(dialog._cancel_btn.isDefault())
        self.assertTrue(dialog._cancel_btn.hasFocus())
        self.assertFalse(dialog._confirm_btn.autoDefault())
        self.assertFalse(dialog.grab().isNull())
        QTest.mouseClick(dialog._confirm_btn, Qt.MouseButton.LeftButton)
        self.assertEqual(dialog.result(), QDialog.DialogCode.Accepted)
        self.assertFalse(request.decision.done())

    def test_row_deltas_are_relative_to_the_reference_in_both_directions(self):
        for reverse, parts in ((False, ("后退 8.0 cm", "右移 0.6 cm")),
                               (True, ("前进 8.0 cm", "左移 0.6 cm"))):
            with self.subTest(reverse=reverse):
                dialog, request = self.show_request(straighten=False, reverse=reverse, enabled=True)
                text = " ".join(label.text() for label in dialog.findChildren(QLabel))
                for part in ("同侧横排调整", "距目标 8.0 cm", "目标修正量", "已开启", *parts):
                    self.assertIn(part, text)
                self.assertNotIn("向右转", text)
                dialog._cancel_btn.click()
                self.assertEqual(dialog.result(), QDialog.DialogCode.Rejected)
                self.assertFalse(request.decision.done())

    def test_return_enter_escape_and_default_space_do_not_approve(self):
        for key in (Qt.Key.Key_Return, Qt.Key.Key_Enter, Qt.Key.Key_Escape, Qt.Key.Key_Space):
            with self.subTest(key=key):
                dialog, request = self.show_request()
                source = dialog.focusWidget() if key == Qt.Key.Key_Space else dialog._confirm_btn
                QTest.keyClick(source, key)
                self.assertFalse(dialog.isVisible())
                self.assertEqual(dialog.result(), QDialog.DialogCode.Rejected)
                self.assertFalse(request.decision.done())

    def test_english_preview(self):
        self.addCleanup(i18n.set_language, i18n.get_language())
        i18n.set_language("en")
        dialog, _ = self.show_request(reverse=True)
        text = " ".join(label.text() for label in dialog.findChildren(QLabel))
        for part in ("Align heading only", "turn left 6.0°", "Off", "Unknown (timeout)", "This time only"):
            self.assertIn(part, text)

    def test_column_confirmation_covers_the_live_route_once(self):
        self.addCleanup(i18n.set_language, i18n.get_language())
        for lang in ("zh", "en"):
            i18n.set_language(lang)
            for reverse in (False, True):
                with self.subTest(lang=lang, reverse=reverse):
                    dialog, request = self.show_request(straighten=False, column=True, reverse=reverse)
                    plan = request.column_plan
                    self.assertIs(dialog._preview._transition, plan)
                    self.assertEqual(dialog._preview._slots["f"], plan.path[-1])
                    self.assertEqual(dialog._preview._slots["r"], FormationSlot(0., 0., 0.))
                    text = " ".join(label.text() for label in dialog.findChildren(QLabel))
                    if lang == "zh":
                        expected = ("基准正后方 80 cm" if reverse else "基准正前方 80 cm",
                                    "左侧 66.8 cm" if reverse else "右侧 66.8 cm",
                                    "停稳复核", "虚线绕行", "仅本次路线有效")
                        self.assertEqual(dialog._confirm_btn.text(), "确认全程换列")
                    else:
                        expected = ("80 cm directly behind" if reverse else "80 cm directly ahead",
                                    "66.8 cm left" if reverse else "66.8 cm right",
                                    "stop for checks", "dashed arc", "This route only")
                        self.assertEqual(dialog._confirm_btn.text(), "Confirm entire route")
                    for part in (*expected, "6.4 cm", "67.1 cm", "1.7°", "90 cm", "6 cm/s", "12 cm/s",
                                 "5°/s", f"{plan.length_m * 100:.0f} cm"):
                        self.assertIn(part, text)
                    self.assertNotIn(f"{request.distance_m * 100:.1f} cm", text)
                    self.assertTrue(dialog._cancel_btn.isDefault())
                    self.assertFalse(dialog._confirm_btn.autoDefault())
                    self.assertFalse(dialog._preview.grab().isNull())
                    if reverse:
                        QTest.keyClick(dialog._confirm_btn, Qt.Key.Key_Return)
                        self.assertEqual(dialog.result(), QDialog.DialogCode.Rejected)
                    else:
                        dialog._confirm_btn.click()
                        self.assertEqual(dialog.result(), QDialog.DialogCode.Accepted)
                    self.assertFalse(request.decision.done())

    def test_ordinary_layout_shows_direct_distance_only_and_noncompact_alignment_stays_in_place(self):
        for straighten in (False, True):
            with self.subTest(straighten=straighten):
                dialog, request = self.show_request(straighten=straighten, compact=False)
                text = " ".join(label.text() for label in dialog.findChildren(QLabel))
                self.assertIsNone(dialog._preview)
                self.assertNotIn("同侧横排", text)
                self.assertNotIn("预计行程", text)
                self.assertIn("6 cm/s", text)
                self.assertIn("5°/s", text)
                if straighten:
                    self.assertIn("原地调整", text)
                    self.assertIn("向右转 6.0°", text)
                    self.assertNotIn("直线距离", text)
                else:
                    self.assertIn("双机队形排布", text)
                    self.assertIn("直线距离 127.3 cm", text)
                    self.assertIn("前方 90.0 cm", text)
                dialog._cancel_btn.click()
                self.assertFalse(request.decision.done())

    def test_short_screen_keeps_readbacks_above_the_plot_and_cancel_in_reach(self):
        screen = SimpleNamespace(availableGeometry=lambda: QRect(0, 0, 533, 500))
        with patch.object(LocalAdjustmentDialog, "screen", return_value=screen):
            dialog, request = self.show_request(straighten=False, column=True)
            scroll = dialog.findChild(QScrollArea)
            self.assertIsNotNone(scroll)
            self.assertGreater(scroll.verticalScrollBar().maximum(), 0)
            labels = {label.text(): label for label in dialog.findChildren(QLabel)}
            viewport = scroll.viewport()
            for value in ("已关闭", "未知（超时）"):
                cell = labels[value]
                self.assertTrue(viewport.rect().contains(cell.mapTo(viewport, cell.rect().center())))
            before = dialog._cancel_btn.mapTo(dialog, dialog._cancel_btn.rect().center())
            scroll.verticalScrollBar().setValue(scroll.verticalScrollBar().maximum())
            self.app.processEvents()
            self.assertTrue(dialog.rect().contains(before))
            self.assertEqual(before, dialog._cancel_btn.mapTo(dialog, dialog._cancel_btn.rect().center()))
            dialog._cancel_btn.click()
            self.assertFalse(request.decision.done())

    def test_avoidance_readbacks_distinguish_unverified_on_and_all_unknown_states(self):
        self.addCleanup(i18n.set_language, i18n.get_language())
        states = (
            (AvoidanceState(False, True, "mismatch"), "开启（与请求不符，未核验）", "On (request mismatch, unverified)"),
            (AvoidanceState(True, False, "mismatch"), "已关闭（与请求不符）", "Off (request mismatch)"),
            (AvoidanceState(False, None, "pending"), "未知（等待读回）", "Unknown (pending)"),
            (AvoidanceState(True, None, "unsupported"), "未知（不支持回读）", "Unknown (read-back unsupported)"),
            (AvoidanceState(True, None, "error"), "未知", "Unknown"),
            (AvoidanceState(True, None, "error", timed_out=True), "未知（超时）", "Unknown (timeout)"),
        )
        for state, zh, en in states:
            for lang, result in (("zh", zh), ("en", en)):
                with self.subTest(state=state, language=lang):
                    i18n.set_language(lang)
                    dialog, request = self.show_request(readings=(state, AvoidanceState(False, False, "verified")))
                    labels = {label.text() for label in dialog.findChildren(QLabel)}
                    self.assertIn(result, labels)
                    self.assertNotIn("已开启" if lang == "zh" else "On", labels)
                    dialog.reject()
                    self.assertFalse(request.decision.done())


class FormationDialogTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_preset_populates_fields_and_layout_accepts(self):
        dialog = FormationLayoutDialog(
            ["reference", "follower"],
            {"reference": "Reference", "follower": "Follower"},
            "reference",
        )
        self.assertAlmostEqual(dialog._spacing_spin.value(), 80)
        self.assertAlmostEqual(dialog._spacing_spin.minimum(), 40)
        dialog._spacing_spin.setValue(100)
        dialog._apply_preset()
        self.assertEqual(dialog._forward_boxes["reference"].value(), 0.0)
        self.assertFalse(dialog._forward_boxes["reference"].isEnabled())
        self.assertAlmostEqual(dialog._forward_boxes["follower"].value(), 0.0)
        self.assertAlmostEqual(dialog._left_boxes["follower"].value(), -100)
        self.assertAlmostEqual(dialog._yaw_boxes["follower"].value(), 0.0)

        preview = dialog._preview.grab()
        self.assertFalse(preview.isNull())
        dialog._accept_layout()
        self.assertEqual(dialog.result(), QDialog.DialogCode.Accepted)
        self.assertEqual(dialog.mode, "layout")
        self.assertEqual(dialog.layout["follower"].left_m, -1.0)

    def test_centimetres_in_editor_metres_in_preview_and_result(self):
        self.addCleanup(i18n.set_language, i18n.get_language())
        for lang in ("zh", "en"):
            with self.subTest(lang=lang):
                i18n.set_language(lang)
                dialog = FormationLayoutDialog(["r", "f"], {}, "r")
                dialog._preset_combo.setCurrentIndex(dialog._preset_combo.findData(PRESET_COLUMN))
                self.assertEqual(dialog._spacing_spin.text(), "80 cm")
                self.assertEqual(dialog._spacing_spin.singleStep(), 5)
                dialog._spacing_spin.stepUp()
                dialog._apply_preset()
                self.assertEqual(abs(dialog._forward_boxes["f"].value()), 85)
                self.assertAlmostEqual(abs(dialog._preview._slots["f"].forward_m), .85)
                labels = [label.text() for label in dialog.findChildren(QLabel)]
                self.assertEqual(sum("(cm)" in text for text in labels), 2)
                self.assertTrue(any("40 cm" in text and "80 cm" in text for text in labels))
                dialog._forward_boxes["f"].setValue(-12)
                dialog._left_boxes["f"].setValue(67)
                dialog._yaw_boxes["f"].setValue(3.5)
                self.assertEqual(dialog._left_boxes["f"].text(), "67 cm")
                expected = FormationSlot(-.12, .67, 3.5)
                self.assertEqual(dialog._preview._slots["f"], expected)
                dialog._accept_layout()
                self.assertEqual(dialog.layout["f"], expected)

    def test_preview_labels_avoid_overlap_and_columns_only_show_for_grid(self):
        dialog = FormationLayoutDialog(
            ["reference", "follower"],
            {"reference": "机构的", "follower": "宇凡的"},
            "reference",
        )
        dialog._preview.resize(480, 260)
        labels = dialog._preview._label_rects([
            (200.0, 120.0, "机构的（基准）"),
            (270.0, 120.0, "宇凡的"),
        ])
        self.assertEqual(len(labels), 2)
        self.assertTrue(all(label is not None for label in labels))
        self.assertFalse(labels[0].intersects(labels[1]))
        for label in labels:
            self.assertGreaterEqual(label.left(), 2)
            self.assertGreaterEqual(label.top(), 2)
            self.assertLessEqual(label.right(), dialog._preview.width() - 2)
            self.assertLessEqual(label.bottom(), dialog._preview.height() - 2)

        self.assertTrue(dialog._columns_spin.isHidden())
        dialog._preset_combo.setCurrentIndex(
            dialog._preset_combo.findData(PRESET_GRID))
        self.assertFalse(dialog._columns_spin.isHidden())

    def test_current_slots_keep_follower_on_its_current_side(self):
        dialog = FormationLayoutDialog(
            ["reference", "follower"],
            {"reference": "Reference", "follower": "Follower"},
            "reference",
            current_slots={
                "reference": FormationSlot(0.0, 0.0, 0.0),
                "follower": FormationSlot(0.0, 0.7, 0.0),
            },
        )
        self.assertAlmostEqual(dialog._left_boxes["follower"].value(), 70)
        self.assertAlmostEqual(dialog._spacing_spin.value(), 70)
        dialog._spacing_spin.setValue(80)
        dialog._apply_preset()
        self.assertAlmostEqual(dialog._left_boxes["follower"].value(), 80)
        self.assertAlmostEqual(dialog._forward_boxes["follower"].value(), 0.0)

    def test_straighten_button_returns_straighten_mode(self):
        dialog = FormationLayoutDialog(
            ["reference", "follower"],
            {"reference": "Reference", "follower": "Follower"},
            "reference",
        )
        dialog._choose_straighten()
        self.assertEqual(dialog.result(), QDialog.DialogCode.Accepted)
        self.assertEqual(dialog.mode, "straighten")
        self.assertIsNone(dialog.layout)

    def test_column_pair_does_not_default_to_crossing_perpendicular_row(self):
        dialog = FormationLayoutDialog(
            ["a", "b"], {}, "a",
            current_slots={"a": (0, 0, 0), "b": (.73, -.02, 3)})
        self.assertEqual(dialog._preset_combo.currentData(), PRESET_COLUMN)
        self.assertAlmostEqual(dialog._spacing_spin.minimum(), 80)
        self.assertAlmostEqual(dialog._forward_boxes["b"].value(), 80)
        self.assertAlmostEqual(dialog._left_boxes["b"].value(), 0.)

    def test_layout_rejects_too_close_targets_even_between_followers(self):
        dialog = FormationLayoutDialog(["a", "b", "c"], {}, "a")
        self.assertAlmostEqual(dialog._spacing_spin.minimum(), 80)
        with patch("formation_dialog.QMessageBox.warning") as warning:
            for left in (-79, -159):
                dialog._left_boxes["b"].setValue(left)
                dialog._accept_layout()
                self.assertIsNone(dialog.layout)
            self.assertEqual(warning.call_count, 2)

    def test_row_keeps_live_spacing_and_never_rounds_inward(self):
        for left, expected in ((-.407, -41), (.37, 40), (.479, 48), (-1., -100)):
            with self.subTest(left=left):
                dialog = FormationLayoutDialog(
                    ["a", "b"], {}, "a",
                    current_slots={"a": (0, 0, 0), "b": (-.07, left, 4)})
                self.assertAlmostEqual(dialog._left_boxes["b"].value(), expected)
                self.assertAlmostEqual(dialog._spacing_spin.value(), abs(expected))
                dialog._preset_combo.setCurrentIndex(dialog._preset_combo.findData(PRESET_COLUMN))
                self.assertGreaterEqual(dialog._spacing_spin.value(), 80)
                dialog._preset_combo.setCurrentIndex(dialog._preset_combo.findData(PRESET_ROW))
                self.assertAlmostEqual(dialog._spacing_spin.value(), abs(expected))
                dialog._spacing_spin.setValue(40)
                dialog._apply_preset()
                self.assertAlmostEqual(abs(dialog._preview._slots["b"].left_m), .40)
                if abs(left) < .42:
                    self.assertFalse(dialog._apply_btn.isEnabled())
                    self.assertFalse(dialog._path_warning.isHidden())
                else:
                    dialog._accept_layout()
                    self.assertAlmostEqual(abs(dialog.layout["b"].left_m), .40)

    def test_staged_column_shows_actual_opening_and_final_target(self):
        self.addCleanup(i18n.set_language, i18n.get_language())
        for lang in ("zh", "en"):
            i18n.set_language(lang)
            for side in (-1, 1):
                for direction in (-1, 1):
                    with self.subTest(language=lang, side=side, direction=direction):
                        # Mirror the same close-row pose in the reference frame.
                        start = FormationSlot(direction * .06440518584, side * .6681892293, 1.73486)
                        dialog = FormationLayoutDialog(
                            ["f", "r"], {}, "r", current_slots={"r": (0., 0., 0.), "f": start})
                        self.assertIsNone(dialog.column_start)
                        self.assertIsNone(dialog._preview._transition)
                        dialog._preset_combo.setCurrentIndex(dialog._preset_combo.findData(PRESET_COLUMN))
                        dialog._preset_btn.click()
                        self.assertEqual(dialog._spacing_spin.text(), "80 cm")
                        self.assertEqual(dialog._forward_boxes["f"].value(), direction * 80)
                        self.assertTrue(dialog._apply_btn.isEnabled())
                        self.assertTrue(dialog._path_warning.isHidden())
                        self.assertFalse(dialog._route_summary.isHidden())
                        self.assertIn("67.1 cm", dialog._route_summary.text())
                        self.assertIn("90 cm", dialog._route_summary.text())
                        self.assertIn("1.7°", dialog._route_summary.text())
                        self.assertIn("避障" if lang == "zh" else "avoidance", dialog._route_summary.text())
                        self.assertIn("在本机确认" if lang == "zh" else "confirm the route locally",
                                      dialog._route_summary.text().lower())
                        self.assertNotIn("避障已开启", dialog._route_summary.text())
                        plan = dialog._preview._transition
                        self.assertEqual(plan.path[0], start)
                        self.assertEqual(plan.opening, FormationSlot(start.forward_m, side * .9, start.yaw_deg))
                        self.assertEqual(plan.path[-1], FormationSlot(direction * .80, 0., 0.))
                        self.assertIn(f"{plan.length_m * 100:.0f} cm", dialog._route_summary.text())
                        self.assertFalse(dialog._preview.grab().isNull())
                        dialog._apply_btn.click()
                        self.assertEqual(dialog.mode, "layout")
                        self.assertEqual(dialog.column_start, start)
                        self.assertEqual(dialog.layout["f"], plan.path[-1])

    def test_editing_the_target_clears_or_recomputes_the_staged_route(self):
        dialog = FormationLayoutDialog(
            ["r", "f"], {}, "r",
            current_slots={"r": (0., 0., 0.), "f": (-.014633, .658713, 3.177)})
        self.assertTrue(dialog._apply_btn.isEnabled())
        dialog._preset_combo.setCurrentIndex(dialog._preset_combo.findData(PRESET_COLUMN))
        dialog._apply_preset()
        self.assertEqual(dialog._forward_boxes["f"].text(), "-80 cm")
        self.assertTrue(dialog._apply_btn.isEnabled())
        self.assertIn("65.9 cm", dialog._route_summary.text())
        dialog._forward_boxes["f"].setValue(-79)
        self.assertFalse(dialog._apply_btn.isEnabled())
        self.assertIsNone(dialog._preview._transition)
        self.assertTrue(dialog._route_summary.isHidden())
        self.assertTrue(dialog._straighten_btn.isEnabled())
        with patch("formation_dialog.QMessageBox.warning") as warning:
            dialog._accept_layout()
            warning.assert_called_once()
        self.assertIsNone(dialog.layout)
        dialog._forward_boxes["f"].setValue(-95)
        self.assertEqual(dialog._preview._transition.path[-1], FormationSlot(-.95, 0., 0.))
        dialog._yaw_boxes["f"].setValue(1.)
        self.assertFalse(dialog._apply_btn.isEnabled())
        self.assertIsNone(dialog._preview._transition)
        dialog._yaw_boxes["f"].setValue(0.)
        dialog._left_boxes["f"].setValue(-100)
        self.assertFalse(dialog._apply_btn.isEnabled())
        self.assertIsNone(dialog._preview._transition)
        dialog._preset_combo.setCurrentIndex(dialog._preset_combo.findData(PRESET_ROW))
        dialog._apply_preset()
        self.assertEqual(dialog._spacing_spin.text(), "66 cm")
        self.assertTrue(dialog._path_warning.isHidden())
        self.assertTrue(dialog._apply_btn.isEnabled())
        self.assertIsNone(dialog._preview._transition)
        dialog._apply_btn.click()
        self.assertIsNone(dialog.column_start)

    def test_short_clearance_and_excessive_yaw_block_both_close_motions(self):
        for left, yaw in ((.419, 0.), (-.69265, 21.804), (.7, -16.)):
            with self.subTest(left=left, yaw=yaw):
                dialog = FormationLayoutDialog(
                    ["r", "f"], {}, "r",
                    current_slots={"r": (0., 0., 0.), "f": (.09349, left, yaw)})
                dialog._preset_combo.setCurrentIndex(dialog._preset_combo.findData(PRESET_COLUMN))
                dialog._apply_preset()
                self.assertFalse(dialog._apply_btn.isEnabled())
                self.assertFalse(dialog._straighten_btn.isEnabled())
                self.assertIsNone(dialog._preview._transition)
                self.assertFalse(dialog._path_warning.isHidden())
                if yaw:
                    self.assertIn(f"{abs(yaw):.1f}°", dialog._path_warning.text())
                    self.assertIn("15°", dialog._path_warning.text())
                with patch("formation_dialog.QMessageBox.warning") as warning:
                    dialog._accept_layout()
                    warning.assert_called_once()
                dialog._choose_straighten()
                self.assertIsNone(dialog.mode)
                self.assertIsNone(dialog.column_start)

    def test_straighten_does_not_submit_the_previewed_route(self):
        dialog = FormationLayoutDialog(
            ["r", "f"], {}, "r",
            current_slots={"r": (0., 0., 0.), "f": (.06, -.66, 2.)})
        dialog._preset_combo.setCurrentIndex(dialog._preset_combo.findData(PRESET_COLUMN))
        dialog._apply_preset()
        self.assertIsNotNone(dialog._preview._transition)
        dialog._straighten_btn.click()
        self.assertEqual(dialog.mode, "straighten")
        self.assertIsNone(dialog.layout)
        self.assertIsNone(dialog.column_start)

    def test_preset_edits_disarm_the_old_route_and_enter_only_commits_numbers(self):
        dialog = FormationLayoutDialog(
            ["r", "f"], {}, "r",
            current_slots={"r": (0., 0., 0.), "f": (.06, -.66, 2.)})
        dialog.show()
        self.addCleanup(dialog.close)
        dialog._preset_combo.setCurrentIndex(dialog._preset_combo.findData(PRESET_COLUMN))
        self.assertFalse(dialog._apply_btn.isEnabled())
        dialog._preset_btn.click()
        self.assertIsNotNone(dialog._preview._transition)
        dialog._spacing_spin.setValue(90)
        self.assertTrue(dialog._route_summary.isHidden())
        self.assertIsNone(dialog._preview._transition)
        self.assertFalse(dialog._apply_btn.isEnabled())
        with patch("formation_dialog.QMessageBox.warning") as warning:
            dialog._accept_layout()
            warning.assert_called_once()
        self.assertIsNone(dialog.column_start)
        dialog._preset_btn.click()
        box = dialog._forward_boxes["f"]
        box.setFocus()
        box.lineEdit().selectAll()
        QTest.keyClicks(box, "85")
        QTest.keyClick(box, Qt.Key.Key_Return)
        self.assertEqual(dialog._preview._transition.path[-1], FormationSlot(.85, 0., 0.))
        self.assertIsNone(dialog.mode)
        self.assertIsNone(dialog.column_start)
        dialog._apply_btn.click()
        self.assertIsNotNone(dialog.column_start)
        self.assertAlmostEqual(dialog.layout["f"].forward_m, .85)

    def test_grid_tight_spacing_only_for_a_single_pair_row(self):
        dialog = FormationLayoutDialog(["a", "b"], {}, "a")
        dialog._spacing_spin.setValue(43)
        dialog._preset_combo.setCurrentIndex(dialog._preset_combo.findData(PRESET_GRID))
        for columns in (1, 2, 1, 2):
            dialog._columns_spin.setValue(columns)
            self.assertAlmostEqual(dialog._spacing_spin.minimum(), 40 if columns == 2 else 80)
            self.assertAlmostEqual(dialog._spacing_spin.value(), 43 if columns == 2 else 80)
        group = FormationLayoutDialog(["a", "b", "c"], {}, "a")
        group._preset_combo.setCurrentIndex(group._preset_combo.findData(PRESET_GRID))
        for columns in (1, 2, 3):
            group._columns_spin.setValue(columns)
            self.assertAlmostEqual(group._spacing_spin.minimum(), 80)

    def test_manually_edited_column_and_turned_targets_need_more_clearance(self):
        dialog = FormationLayoutDialog(["a", "b"], {}, "a")
        with patch("formation_dialog.QMessageBox.warning") as warning:
            for forward, left, yaw in ((79, 0, 0), (0, 40, 90)):
                dialog._forward_boxes["b"].setValue(forward)
                dialog._left_boxes["b"].setValue(left)
                dialog._yaw_boxes["b"].setValue(yaw)
                dialog._accept_layout()
                self.assertIsNone(dialog.layout)
            self.assertEqual(warning.call_count, 2)


if __name__ == "__main__":
    unittest.main()
