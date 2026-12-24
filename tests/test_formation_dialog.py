import os
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt6.QtWidgets import QApplication, QDialog

from formation_dialog import FormationLayoutDialog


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


if __name__ == "__main__":
    unittest.main()
