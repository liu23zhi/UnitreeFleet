import unittest

from formation_layout import (
    PRESET_COLUMN,
    PRESET_GRID,
    PRESET_ROW,
    FormationSlot,
    normalize_slots,
    preset_slots,
)


class FormationLayoutTests(unittest.TestCase):
    def test_row_preset_keeps_reference_fixed_and_orders_sides(self):
        slots = preset_slots(["reference", "right", "far_right"], "reference",
                             PRESET_ROW, 0.8)
        self.assertEqual(slots["reference"], FormationSlot(0.0, 0.0, 0.0))
        self.assertEqual(slots["right"], FormationSlot(0.0, -0.8, 0.0))
        self.assertEqual(slots["far_right"], FormationSlot(0.0, -1.6, 0.0))

    def test_column_preset_uses_forward_offsets_relative_to_reference(self):
        slots = preset_slots(["reference", "behind", "farther"], "reference",
                             PRESET_COLUMN, 0.9)
        self.assertEqual(slots["reference"], FormationSlot(0.0, 0.0, 0.0))
        self.assertEqual(slots["behind"], FormationSlot(-0.9, 0.0, 0.0))
        self.assertEqual(slots["farther"], FormationSlot(-1.8, 0.0, 0.0))

    def test_grid_preset_anchors_reference_cell_at_origin(self):
        slots = preset_slots(["A", "B", "C", "D", "E"], "C",
                             PRESET_GRID, 1.0, columns=2)
        self.assertEqual(slots["C"], FormationSlot(0.0, 0.0, 0.0))
        self.assertEqual(slots["A"], FormationSlot(1.0, 0.0, 0.0))
        self.assertEqual(slots["B"], FormationSlot(1.0, -1.0, 0.0))
        self.assertEqual(slots["D"], FormationSlot(0.0, -1.0, 0.0))
        self.assertEqual(slots["E"], FormationSlot(-1.0, 0.0, 0.0))

    def test_row_preset_preserves_current_left_right_sides_and_near_order(self):
        current = {
            "reference": FormationSlot(0.0, 0.0, 0.0),
            "left_far": FormationSlot(0.0, 1.5, 0.0),
            "right": FormationSlot(0.0, -0.4, 0.0),
            "left_near": FormationSlot(0.0, 0.3, 0.0),
        }
        slots = preset_slots(
            ["reference", "left_far", "right", "left_near"], "reference",
            PRESET_ROW, 0.8, current_slots=current)
        self.assertEqual(slots["reference"], FormationSlot(0.0, 0.0, 0.0))
        self.assertEqual(slots["left_near"], FormationSlot(0.0, 0.8, 0.0))
        self.assertEqual(slots["left_far"], FormationSlot(0.0, 1.6, 0.0))
        self.assertEqual(slots["right"], FormationSlot(0.0, -0.8, 0.0))

    def test_column_preset_preserves_current_front_back_sides(self):
        current = {
            "reference": FormationSlot(0.0, 0.0, 0.0),
            "ahead_far": FormationSlot(1.4, 0.0, 0.0),
            "behind": FormationSlot(-0.5, 0.0, 0.0),
            "ahead_near": FormationSlot(0.2, 0.0, 0.0),
        }
        slots = preset_slots(
            ["reference", "ahead_far", "behind", "ahead_near"], "reference",
            PRESET_COLUMN, 0.8, current_slots=current)
        self.assertEqual(slots["ahead_near"], FormationSlot(0.8, 0.0, 0.0))
        self.assertEqual(slots["ahead_far"], FormationSlot(1.6, 0.0, 0.0))
        self.assertEqual(slots["behind"], FormationSlot(-0.8, 0.0, 0.0))

    def test_normalize_slots_accepts_sequences_and_forces_reference_origin(self):
        slots = normalize_slots(
            ["reference", "follower"],
            "reference",
            {"reference": (0, 0, 0), "follower": (1.0, -0.5, 25)},
        )
        self.assertEqual(slots["reference"], FormationSlot(0.0, 0.0, 0.0))
        self.assertEqual(slots["follower"], FormationSlot(1.0, -0.5, 25.0))

    def test_invalid_telemetry_does_not_trigger_a_list_order_fallback(self):
        with self.assertRaises(ValueError):
            preset_slots(["a", "b"], "a", PRESET_ROW, .80, current_slots={"a": (0, 0, 0)})

    def test_single_line_grid_preserves_current_side(self):
        for columns, current, target in [(2, (-.07, .7, 4), (0., .8, 0.)),
                                          (1, (.7, -.01, 4), (.8, 0., 0.))]:
            slots = preset_slots(["a", "b"], "a", PRESET_GRID, .8, columns,
                                 current_slots={"a": (0, 0, 0), "b": current})
            self.assertEqual(slots["b"], FormationSlot(*target))

    def test_normalize_slots_rejects_missing_devices_and_nonzero_reference(self):
        with self.assertRaises(ValueError):
            normalize_slots(
                ["reference", "follower"], "reference",
                {"reference": (0, 0, 0)},
            )
        with self.assertRaises(ValueError):
            normalize_slots(
                ["reference", "follower"], "reference",
                {"reference": (0.2, 0, 0), "follower": (0, 0.5, 0)},
            )


if __name__ == "__main__":
    unittest.main()
