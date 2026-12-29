import os
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt6.QtWidgets import QApplication, QDialog

from formation_dialog import FormationLayoutDialog
from formation_layout import PRESET_COLUMN, PRESET_GRID, FormationSlot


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
        dialog._spacing_spin.setValue(1.0)
        dialog._apply_preset()
        self.assertEqual(dialog._forward_boxes["reference"].value(), 0.0)
        self.assertFalse(dialog._forward_boxes["reference"].isEnabled())
        self.assertAlmostEqual(dialog._forward_boxes["follower"].value(), 0.0)
        self.assertAlmostEqual(dialog._left_boxes["follower"].value(), -1.0)
        self.assertAlmostEqual(dialog._yaw_boxes["follower"].value(), 0.0)

        preview = dialog._preview.grab()
        self.assertFalse(preview.isNull())
        dialog._accept_layout()
        self.assertEqual(dialog.result(), QDialog.DialogCode.Accepted)
        self.assertEqual(dialog.mode, "layout")
        self.assertEqual(dialog.layout["follower"].left_m, -1.0)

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
        dialog._spacing_spin.setValue(0.8)
        dialog._apply_preset()
        self.assertAlmostEqual(dialog._left_boxes["follower"].value(), 0.8)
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
        self.assertAlmostEqual(dialog._forward_boxes["b"].value(), .80)
        self.assertAlmostEqual(dialog._left_boxes["b"].value(), 0.)

    def test_layout_rejects_too_close_targets_even_between_followers(self):
        dialog = FormationLayoutDialog(["a", "b", "c"], {}, "a")
        self.assertGreaterEqual(dialog._spacing_spin.minimum(), .80)
        with patch("formation_dialog.QMessageBox.warning") as warning:
            for left in (-.79, -1.59):
                dialog._left_boxes["b"].setValue(left)
                dialog._accept_layout()
                self.assertIsNone(dialog.layout)
            self.assertEqual(warning.call_count, 2)


if __name__ == "__main__":
    unittest.main()
