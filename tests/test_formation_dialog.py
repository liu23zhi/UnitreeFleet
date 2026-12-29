import os
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt6.QtWidgets import QApplication, QDialog, QLabel

import i18n
from formation_dialog import FormationLayoutDialog
from formation_layout import PRESET_COLUMN, PRESET_GRID, PRESET_ROW, FormationSlot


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

    def test_near_row_to_column_is_blocked_before_submitting_the_layout(self):
        dialog = FormationLayoutDialog(
            ["r", "f"], {}, "r",
            current_slots={"r": (0., 0., 0.), "f": (-.014633, .658713, 3.177)})
        self.assertTrue(dialog._apply_btn.isEnabled())
        dialog._preset_combo.setCurrentIndex(dialog._preset_combo.findData(PRESET_COLUMN))
        dialog._apply_preset()
        self.assertEqual(dialog._spacing_spin.text(), "80 cm")
        self.assertEqual(dialog._forward_boxes["f"].text(), "-80 cm")
        self.assertFalse(dialog._apply_btn.isEnabled())
        self.assertTrue(dialog._straighten_btn.isEnabled())
        self.assertIn("65.9 cm", dialog._path_warning.text())
        self.assertIn("102.5 cm", dialog._path_warning.text())
        with patch("formation_dialog.QMessageBox.warning") as warning:
            dialog._accept_layout()
            warning.assert_called_once()
        self.assertIsNone(dialog.layout)
        dialog._preset_combo.setCurrentIndex(dialog._preset_combo.findData(PRESET_ROW))
        dialog._apply_preset()
        self.assertEqual(dialog._spacing_spin.text(), "66 cm")
        self.assertTrue(dialog._path_warning.isHidden())
        self.assertTrue(dialog._apply_btn.isEnabled())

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
