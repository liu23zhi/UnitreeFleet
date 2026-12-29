import math
import unittest

from formation_layout import (
    PRESET_COLUMN,
    PRESET_GRID,
    PRESET_ROW,
    FormationSlot,
    compact_approach,
    compact_commands,
    compact_path_ok,
    layout_clearance_ok,
    normalize_slots,
    outward_axis,
    outward_velocity,
    plan_column_transition,
    preset_slots,
    relative_slot,
    segment_distance,
    slot_pose,
)


class FormationLayoutTests(unittest.TestCase):
    def test_close_row_to_column_widens_before_going_around_the_reference(self):
        origin = (0., 0.)
        for side in (-1., 1.):
            for goal in (.80, -.80, .90, 1.25, -1.25):
                with self.subTest(side=side, goal=goal):
                    start = FormationSlot(.064405, side * .668189, 1.735)
                    end = FormationSlot(goal, 0., 0.)
                    plan = plan_column_transition(start, end)
                    self.assertEqual(plan.path[0], start)
                    self.assertEqual(plan.opening, FormationSlot(start.forward_m, side * .90, start.yaw_deg))
                    self.assertEqual(plan.path[-1], end)
                    points = [slot_pose(slot)[:2] for slot in plan.path]
                    self.assertGreater(plan.length_m, math.dist(points[0], points[-1]))
                    if goal == .80:
                        self.assertAlmostEqual(segment_distance(origin, points[0], points[-1]), .5379, places=4)
                        self.assertAlmostEqual(plan.length_m, 1.69, places=2)
                    for a, b in zip(points[1:], points[2:]):
                        self.assertGreaterEqual(side * b[1], 0.)
                        self.assertGreaterEqual(segment_distance(origin, a, b), .80 - 1e-9)
                        turn = math.atan2(b[1], b[0]) - math.atan2(a[1], a[0])
                        self.assertLessEqual(abs(math.remainder(turn, math.tau)), math.radians(10.) + 1e-9)

    def test_column_transition_is_only_for_viable_close_rows_and_axial_targets(self):
        start, end = FormationSlot(0., -.67, 0.), FormationSlot(.80, 0., 0.)
        for pose in ((0., .419, 0.), (0., .8, 0.), (.55, .50, 0.), (.09, -.69, 21.8),
                     (0., .43, 10.), (math.inf, .66, 0.), (0., .67, math.nan)):
            with self.subTest(current=pose):
                self.assertIsNone(plan_column_transition(FormationSlot(*pose), end))
        for pose in ((.79, 0., 0.), (.80, .01, 0.), (-.80, 0., .5), (0., .7, 0.),
                     (10.01, 0., 0.), (math.nan, 0., 0.)):
            with self.subTest(target=pose):
                self.assertIsNone(plan_column_transition(start, FormationSlot(*pose)))
        exact_radius = plan_column_transition(start, FormationSlot(.90, 0., 0.))
        self.assertNotEqual(exact_radius.path[-2], exact_radius.path[-1])

    def test_column_uses_the_reference_body_frame_and_wraps_heading(self):
        heading = math.radians(179.)
        current = relative_slot((1., 2., heading),
                                (1. + .67 * math.sin(heading), 2. - .67 * math.cos(heading),
                                 math.radians(-179.)))
        self.assertAlmostEqual(current.forward_m, 0.)
        self.assertAlmostEqual(current.left_m, -.67)
        self.assertAlmostEqual(current.yaw_deg, 2.)
        self.assertAlmostEqual(segment_distance((1., 2.), (4., 6.), (4., 6.)), 5.)

    def test_outward_only_motion_stays_lateral_at_oblique_headings(self):
        for heading in (0., math.radians(46.), math.pi - .005):
            for side in (-1., 1.):
                with self.subTest(heading=heading, side=side):
                    c, s = math.cos(heading), math.sin(heading)
                    ref = (2., -1., heading)

                    def pose(distance, yaw=.85, forward=.038):
                        return (ref[0] + c*forward - side*s*distance,
                                ref[1] + s*forward + side*c*distance,
                                math.remainder(heading + math.radians(yaw), math.tau))

                    axis = outward_axis(ref, pose(.651), pose(.711))
                    self.assertIsNotNone(axis)
                    current = pose(.666, yaw=-.45, forward=.051)
                    vx, vy, omega = outward_velocity(axis, current, .045, (0., side*.048, 0.))
                    rel = current[2] - heading
                    self.assertAlmostEqual(vx*math.cos(rel) - vy*math.sin(rel), 0.)
                    self.assertAlmostEqual(vx*math.sin(rel) + vy*math.cos(rel), side*.048)
                    self.assertEqual(omega, 0.)
                    self.assertEqual(outward_velocity(axis, current, -.001, (0., side*.048, 0.)),
                                     (0., 0., 0.))
                    for goal in (pose(.59), pose(.711, yaw=4.), pose(.711, forward=.09), pose(-.72)):
                        self.assertIsNone(outward_axis(ref, pose(.651), goal))

    def test_small_adjustments_preserve_initial_demand_only_on_safe_axes(self):
        leader = (0., 0., 0.)
        for sign in (-1., 1.):
            with self.subTest(side=sign):
                current = (.01, sign*.66, 0.)
                start, decayed = (0., sign*.055, 0.), (-.01, sign*.042, 0.)
                result = compact_approach(decayed, start, leader, current,
                                          (.0, sign*.715, 0.), straighten=False)
                self.assertGreater(abs(result[1]), .042)
                self.assertEqual(result[0], decayed[0])
                self.assertLessEqual(math.hypot(*result[:2]), .055 + 1e-9)
                for target in ((.01, sign*.60, 0.), (.07, sign*.75, 0.)):
                    self.assertEqual(compact_approach(decayed, start, leader, current,
                                                      target, straighten=False), decayed)

                turned = compact_approach((0., 0., sign*.05), (0., 0., sign*.087), leader,
                                          current, (.01, sign*.66, sign*math.radians(2.4)),
                                          straighten=True)
                self.assertEqual(turned, (0., 0., sign*.087))
                slowed = compact_approach((0., 0., sign*.023), turned, leader,
                                          current, (.01, sign*.66, sign*math.radians(1.1)),
                                          straighten=True)
                self.assertLess(abs(slowed[2]), .087)
                self.assertEqual(compact_approach((0., 0., 0.), turned, leader,
                                                  current, current, straighten=True), (0., 0., 0.))

    def test_close_rows_check_both_footprints_not_just_radial_distance(self):
        origin = FormationSlot(0., 0., 0.)
        for x, y, yaw, ok in (
                (0., .40, 0., True), (0., -.40, 0., True), (0., .399, 0., False),
                (.4, 0., 0., False), (.28, .29, 0., False), (.80, 0., 0., True),
                (0., .40, 4., False), (0., .44, 4., True), (0., .45, 10., False),
                (0., .70, 16., False), (0., .55, 180., False), (-.038, .593, 2.82, True)):
            with self.subTest(x=x, y=y, yaw=yaw):
                pair = [origin, FormationSlot(x, y, yaw)]
                for a, b in (pair, pair[::-1]):
                    self.assertEqual(layout_clearance_ok({"a": a, "b": b}), ok)
        self.assertFalse(layout_clearance_ok({"a": origin, "b": FormationSlot(0., .5, 0.),
                                             "c": FormationSlot(0., -.5, 0.)}))

    def test_close_paths_cannot_swap_sides_or_depend_on_a_moving_peer(self):
        ref = (0., 0., 0.)
        left = (0., .594, math.radians(2.82))
        self.assertTrue(compact_path_ok(ref, left, (0., .4, 0.)))
        self.assertFalse(compact_path_ok(ref, left, (0., -.4, 0.)))
        self.assertFalse(compact_path_ok(ref, left, (.8, 0., 0.)))
        command = {"a": (0., .12, 0.), "b": (0., .12, 0.)}
        self.assertIsNone(compact_commands({"a": ref, "b": (0., .43, 0.)}, command))
        limited = compact_commands({"a": ref, "b": left}, command)
        self.assertEqual(limited["a"], limited["b"])
        self.assertAlmostEqual(limited["a"][1], .06)

    def test_close_row_reserve_is_checked_on_the_observation_not_the_target(self):
        for sign in (-1., 1.):
            ref = (0., 0., 0.)
            target = (0., sign * .40, 0.)
            self.assertTrue(compact_path_ok(ref, (0., sign * .42, 0.), target))
            self.assertFalse(compact_path_ok(ref, (0., sign * .419, 0.), target))
            self.assertFalse(compact_path_ok(ref, (0., sign * .435, math.radians(4)), target))
            self.assertFalse(compact_path_ok(ref, (0., -sign * .5, 0.), target))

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
