import math
import unittest

from relative_position import (
    estimate_ground_pose,
    formation_safe_target,
    formation_velocity,
    ground_marker_to_map_pose,
    pair_translation_velocities,
)


class RelativePositionTests(unittest.TestCase):
    def test_pair_translation_holds_departure_axis_and_only_slows_the_leader(self):
        for direction in (-1, 1):
            for ahead in ("a", "b"):
                with self.subTest(direction=direction, ahead=ahead):
                    heading = math.pi / 2
                    origins = {"a": (3., 5., heading), "b": (2.34, 5.1, heading+.06)}
                    poses = {rid: (x, y+direction*(.0414 if rid == ahead else .0268), yaw-.03)
                             for rid, (x, y, yaw) in origins.items()}
                    speeds = pair_translation_velocities(poses, origins, "a", direction*.06)
                    for rid, (vx, vy, turn) in speeds.items():
                        yaw = poses[rid][2]
                        self.assertEqual(turn, 0.)
                        self.assertAlmostEqual(vx*math.cos(yaw) - vy*math.sin(yaw), 0.)
                        actual = (vx*math.sin(yaw) + vy*math.cos(yaw)) * direction
                        self.assertAlmostEqual(actual, .045 if rid == ahead else .06)

    def test_manual_markers_are_normalized_to_the_reference_ground_frame(self):
        markers = {
            "reference": (1.0, 2.0, 0.1, math.pi / 4),
            "follower": (3.0, 5.0, 0.2, math.pi / 2),
        }

        pose = ground_marker_to_map_pose(markers, "follower", "reference")

        self.assertAlmostEqual(pose[0], 2.0)
        self.assertAlmostEqual(pose[1], 3.0)
        self.assertAlmostEqual(pose[2], 0.1)
        self.assertAlmostEqual(pose[3], math.pi / 4)

    def test_odometry_delta_is_projected_onto_marked_ground_heading(self):
        marker = (5.0, 8.0, 0.0, math.pi / 2)

        pose = estimate_ground_pose(
            marker,
            initial_pose=(10.0, 20.0, 0.0),
            current_pose=(10.0, 21.0, math.pi / 4),
        )

        self.assertAlmostEqual(pose[0], 4.0)
        self.assertAlmostEqual(pose[1], 8.0)
        self.assertAlmostEqual(pose[2], 3 * math.pi / 4)

    def test_formation_velocity_is_bounded_and_zero_at_target(self):
        command = formation_velocity(
            current_pose=(0.0, 0.0, 0.0),
            target_pose=(10.0, 0.0, math.pi),
        )

        self.assertLessEqual(math.hypot(command[0], command[1]), 0.25)
        self.assertLessEqual(abs(command[2]), 0.35)
        self.assertGreater(command[0], 0.0)

        self.assertEqual(
            formation_velocity((1.0, 2.0, 0.3), (1.0, 2.0, 0.3)),
            (0.0, 0.0, 0.0),
        )

    def test_formation_velocity_can_use_tighter_tolerance_and_lower_speed(self):
        self.assertEqual(
            formation_velocity(
                (0.0, 0.0, 0.0), (0.06, 0.0, 0.0),
                position_tolerance=0.07,
            ),
            (0.0, 0.0, 0.0),
        )
        command = formation_velocity(
            (0.0, 0.0, 0.0), (1.0, 0.0, 0.0),
            position_tolerance=0.05, max_speed=0.10,
        )
        self.assertAlmostEqual(command[0], 0.10)
        self.assertEqual(command[1:], (0.0, 0.0))

    def test_formation_safe_target_orbits_the_reference_instead_of_cutting_across(self):
        reference = (0.0, 0.0, 0.0)
        slot = (0.0, 0.8, 0.0)
        final = (slot[0], slot[1], math.radians(slot[2]))
        waypoint = formation_safe_target(
            (0.8, 0.0, 0.0), reference, slot, final,
            clearance_m=0.75, margin_m=0.04, angle_step_rad=math.radians(10.0),
        )
        self.assertAlmostEqual(waypoint[0], 0.8 * math.cos(math.radians(10.0)))
        self.assertAlmostEqual(waypoint[1], 0.8 * math.sin(math.radians(10.0)))
        self.assertAlmostEqual(waypoint[2], 0.0)

    def test_formation_safe_target_moves_outward_when_starting_inside_margin(self):
        reference = (0.0, 0.0, 0.0)
        slot = (0.8, 0.0, 0.0)
        final = (slot[0], slot[1], math.radians(slot[2]))
        start = (0.33, 0.5715, 0.0)
        waypoint = formation_safe_target(
            start, reference, slot, final,
            clearance_m=0.75, margin_m=0.04, angle_step_rad=math.radians(10.0),
        )
        self.assertAlmostEqual(math.hypot(*waypoint[:2]), 0.8)
        self.assertAlmostEqual(math.atan2(waypoint[1], waypoint[0]),
                               math.atan2(start[1], start[0]))

    def test_formation_safe_target_keeps_a_safe_direct_target(self):
        reference = (0.0, 0.0, 0.0)
        slot = (0.0, 0.8, 0.0)
        final = (slot[0], slot[1], math.radians(slot[2]))
        waypoint = formation_safe_target(
            (0.0, 1.0, 0.0), reference, slot, final,
            clearance_m=0.75, margin_m=0.04, angle_step_rad=math.radians(10.0),
        )
        self.assertEqual(waypoint, final)

    def test_formation_velocity_uses_minimum_approach_speed_and_idle_axes(self):
        command = formation_velocity(
            (0.0, 0.0, 0.0), (0.08, 0.0, math.radians(2.0)),
            position_tolerance=0.05, yaw_tolerance=math.radians(3.0),
            max_speed=0.18, min_speed=0.12,
        )
        self.assertAlmostEqual(math.hypot(command[0], command[1]), 0.12)
        self.assertEqual(command[2], 0.0)

        turn_only = formation_velocity(
            (0.0, 0.0, 0.0), (0.02, 0.0, math.radians(10.0)),
            position_tolerance=0.05, yaw_tolerance=math.radians(3.0),
            max_speed=0.18, min_speed=0.12,
        )
        self.assertEqual(turn_only[:2], (0.0, 0.0))
        self.assertGreater(turn_only[2], 0.0)


if __name__ == "__main__":
    unittest.main()
