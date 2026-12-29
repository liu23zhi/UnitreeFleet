"""Regression checks for recent live captures from 2026-12-24."""
import json
import math
from pathlib import Path
import unittest
from unittest.mock import patch

import numpy as np

from lidar_mapping import (
    PointCloudMap,
    estimate_planar_candidates,
    estimate_planar_preview,
    go2_centers_separated,
    refine_planar_candidate,
    transform_points,
    _inverse_planar_pose,
    _reciprocal_multi_candidate,
    _reciprocal_provisional_pose,
    _prefer_observed_other_robot,
)


FIXTURES = Path(__file__).parent / "testdata" / "pointcloud"


def load_capture(name):
    root = FIXTURES / name
    metadata = json.loads((root / "metadata.json").read_text(encoding="utf-8"))
    devices = metadata["metadata"]["devices"]
    names = list(metadata["clouds"])
    clouds = [
        PointCloudMap.from_pcd(root / metadata["clouds"][device]["file"]).snapshot()
        for device in names
    ]
    centers = [np.asarray(devices[device]["center"], dtype=float) for device in names]
    return names, clouds, centers, devices


class RecentLivePointCloudTests(unittest.TestCase):
    def test_promotion_requires_a_close_inverse_reverse_fit(self):
        centers = (np.array([0.0, 0.0, 0.3]), np.array([0.8, 0.0, 0.3]))

        def fake_raw(_target, _source, *, robot_centers, review_seeds):
            del robot_centers
            # Its inverse moves the source center by about 0.20 m from the
            # forward candidate, beyond the 0.05 m promotion limit.
            review_seeds.append((0.0, -0.2, 0.0, 0.1))
            return ()

        with patch("lidar_mapping._estimate_planar_candidates_raw", side_effect=fake_raw):
            promoted = _reciprocal_provisional_pose(
                np.zeros((0, 3)), np.zeros((0, 3)), centers,
                [(0.0, 0.0, 0.0, 0.0)],
            )
        self.assertIsNone(promoted)

    def _assert_reciprocal(self, forward, reverse, centers, displacement_limit, yaw_limit):
        self.assertEqual(len(forward), 1)
        self.assertEqual(len(reverse), 1)
        inverse = _inverse_planar_pose(reverse[0])
        left = transform_points([centers[0]], forward[0])[0]
        right = transform_points([centers[0]], inverse)[0]
        self.assertLess(math.dist(left[:2], right[:2]), displacement_limit)
        self.assertLess(abs(left[2] - right[2]), 0.03)
        self.assertLess(
            abs(math.remainder(forward[0][3] - inverse[3], math.tau)),
            math.radians(yaw_limit),
        )
        self.assertTrue(go2_centers_separated(forward[0], *centers))

    def test_side_by_side_reciprocal_underconstrained_pose_is_promoted(self):
        names, (source, target), (source_center, target_center), _ = load_capture(
            "live-20261224-205911")
        centers = (source_center, target_center)
        forward = estimate_planar_candidates(
            source, target, robot_centers=centers)
        reverse = estimate_planar_candidates(
            target, source, robot_centers=centers[::-1])

        self._assert_reciprocal(forward, reverse, centers, 0.05, 2.0)
        offset = transform_points([source_center], forward[0])[0] - target_center
        self.assertGreater(math.hypot(*offset[:2]), 0.6)
        self.assertLess(math.hypot(*offset[:2]), 1.5)

        self.assertIsNone(refine_planar_candidate(source, target, forward[0]))
        preserved = refine_planar_candidate(
            source, target, forward[0], allow_unverified_seed=True)
        self.assertIsNotNone(preserved)
        self.assertFalse(preserved.constrained)
        self.assertTrue(preserved.preserved_seed)
        self.assertEqual(preserved.pose, forward[0])
        refined = refine_planar_candidate(
            source, target, forward[0], reciprocal_verified=True)
        self.assertIsNotNone(refined)
        self.assertFalse(refined.constrained)
        np.testing.assert_allclose(refined.pose, forward[0], atol=1e-9)

        preview = estimate_planar_preview(
            source, target, robot_centers=centers)
        self.assertFalse(preview.provisional)
        self.assertEqual(len(preview.poses), 1)
        self.assertEqual(preview.poses[0], forward[0])

    def test_diagonal_capture_stays_physically_plausible_and_reciprocal(self):
        names, (source, target), (source_center, target_center), devices = load_capture(
            "live-20261224-211711")
        centers = (source_center, target_center)
        forward = estimate_planar_candidates(
            source, target, robot_centers=centers)
        reverse = estimate_planar_candidates(
            target, source, robot_centers=centers[::-1])

        self._assert_reciprocal(forward, reverse, centers, 0.08, 6.0)
        offset = transform_points([source_center], forward[0])[0] - target_center
        self.assertGreater(math.hypot(*offset[:2]), 0.35)
        self.assertLess(math.hypot(*offset[:2]), 0.9)
        heading = (
            devices[names[0]]["pose"][3]
            + forward[0][3]
            - devices[names[1]]["pose"][3]
        )
        self.assertLess(abs(math.remainder(heading, math.tau)), math.radians(30))

    def test_near_duplicate_candidates_collapse_by_robot_body_support(self):
        names, clouds, centers, devices = load_capture("20261225-054516-live-575b495f")
        candidates = (
            (2.6564887343027475, -0.9118338863872821, 0.07600286434292294, -1.4961602022305465),
            (2.8701136799107734, -0.6540255240524718, 0.08005611716443876, -1.2885924205864643),
        )

        kept = _prefer_observed_other_robot(
            clouds[1], clouds[0], (centers[1], centers[0]), candidates, "test")

        self.assertEqual(kept, [candidates[0]])

    def test_dense_reciprocal_capture_keeps_seed_when_overlap_ratio_is_low(self):
        names, clouds, _centers, _devices = load_capture("20261225-073250-live-02167339")
        seed = (-0.04297653395727312, 0.005367807307513162,
                -0.04999999999999993, -7.915078800133962e-05)

        result = refine_planar_candidate(
            clouds[1], clouds[0], seed, reciprocal_verified=True)

        self.assertIsNotNone(result)
        self.assertFalse(result.constrained)
        self.assertFalse(result.preserved_seed)
        np.testing.assert_allclose(result.pose, seed, atol=1e-12)

    def test_robot_body_support_selects_the_true_aligned_candidate(self):
        names, clouds, centers, devices = load_capture("live-20261225-051124")
        preview = estimate_planar_preview(
            clouds[1], clouds[0], robot_centers=(centers[1], centers[0]))

        self.assertFalse(preview.provisional)
        self.assertEqual(len(preview.poses), 1)
        self.assertTrue(preview.reciprocal)
        offset = transform_points([centers[1]], preview.poses[0])[0] - centers[0]
        self.assertGreater(math.hypot(*offset[:2]), 0.8)
        refined = refine_planar_candidate(
            clouds[1], clouds[0], preview.poses[0], reciprocal_verified=True)
        self.assertIsNotNone(refined)

    def test_close_parallel_capture_finds_side_by_side_pose(self):
        names, (source, target), (source_center, target_center), devices = load_capture(
            "live-20261224-222612")
        centers = (source_center, target_center)
        forward = estimate_planar_candidates(
            source, target, robot_centers=centers)
        reverse = estimate_planar_candidates(
            target, source, robot_centers=centers[::-1])

        self._assert_reciprocal(forward, reverse, centers, 0.05, 2.0)
        offset = transform_points([source_center], forward[0])[0] - target_center
        separation = math.hypot(*offset[:2])
        heading = (
            devices[names[0]]["pose"][3]
            + forward[0][3]
            - devices[names[1]]["pose"][3]
        )
        target_yaw = devices[names[1]]["pose"][3]
        cosine, sine = math.cos(target_yaw), math.sin(target_yaw)
        lateral = -sine * offset[0] + cosine * offset[1]
        # The observed placement has both heads toward the camera and a narrow
        # left/right gap.  Go2 is 0.31 m wide, so a parallel side-by-side pair
        # must exceed that center spacing.  The previous result (0.288 m,
        # +12 deg, mostly forward) selected a floor alias that overlaps bodies.
        self.assertGreater(separation, 0.32)
        self.assertLess(separation, 0.65)
        self.assertGreater(lateral, 0.30)
        self.assertLess(abs(math.remainder(heading, math.tau)), math.radians(8))

    def test_shifted_side_by_side_capture_is_unique_and_reciprocal(self):
        names, (source, target), (source_center, target_center), devices = load_capture(
            "live-20261224-230407")
        centers = (source_center, target_center)
        forward = estimate_planar_candidates(
            source, target, robot_centers=centers)
        reverse = estimate_planar_candidates(
            target, source, robot_centers=centers[::-1])

        self._assert_reciprocal(forward, reverse, centers, 0.05, 2.0)
        offset = transform_points([source_center], forward[0])[0] - target_center
        separation = math.hypot(*offset[:2])
        heading = (
            devices[names[0]]["pose"][3]
            + forward[0][3]
            - devices[names[1]]["pose"][3]
        )
        self.assertGreater(separation, 0.45)
        self.assertLess(separation, 0.9)
        self.assertLess(abs(math.remainder(heading, math.tau)), math.radians(12))

    def test_multi_candidate_reciprocal_rejects_competing_near_pairs(self):
        centers = (np.array([0.0, 0.0, 0.3]), np.array([0.0, 0.0, 0.3]))
        forward = ((0.0, 0.0, 0.0, 0.0), (0.06, 0.0, 0.0, 0.0))
        reverse = ((0.0, 0.0, 0.0, 0.0), (-0.06, 0.0, 0.0, 0.0))
        with patch("lidar_mapping._estimate_planar_candidates_raw",
                   return_value=reverse):
            selected = _reciprocal_multi_candidate(
                np.zeros((0, 3)), np.zeros((0, 3)), centers, forward)
        self.assertIsNone(selected)

    def test_angled_side_by_side_capture_uses_the_reciprocal_pose(self):
        names, (source, target), (source_center, target_center), devices = load_capture(
            "live-20261224-232151")
        centers = (source_center, target_center)
        forward = estimate_planar_preview(
            source, target, robot_centers=centers)
        reverse = estimate_planar_preview(
            target, source, robot_centers=centers[::-1])

        self.assertFalse(forward.provisional)
        self.assertFalse(reverse.provisional)
        self._assert_reciprocal(forward.poses, reverse.poses, centers, 0.05, 2.0)
        offset = transform_points([source_center], forward.poses[0])[0] - target_center
        separation = math.hypot(*offset[:2])
        heading = (
            devices[names[0]]["pose"][3]
            + forward.poses[0][3]
            - devices[names[1]]["pose"][3]
        )
        self.assertGreater(separation, 0.42)
        self.assertLess(separation, 0.58)
        self.assertLess(abs(math.remainder(heading, math.tau)), math.radians(15))

    def test_latest_side_by_side_capture_is_reciprocal_and_consistent(self):
        names, (source, target), (source_center, target_center), devices = load_capture(
            "live-20261224-212451")
        centers = (source_center, target_center)
        forward = estimate_planar_candidates(
            source, target, robot_centers=centers)
        reverse = estimate_planar_candidates(
            target, source, robot_centers=centers[::-1])

        self._assert_reciprocal(forward, reverse, centers, 0.05, 2.0)
        offset = transform_points([source_center], forward[0])[0] - target_center
        self.assertGreater(math.hypot(*offset[:2]), 0.35)
        self.assertLess(math.hypot(*offset[:2]), 0.9)
        heading = (
            devices[names[0]]["pose"][3]
            + forward[0][3]
            - devices[names[1]]["pose"][3]
        )
        self.assertLess(abs(math.remainder(heading, math.tau)), math.radians(20))


if __name__ == "__main__":
    unittest.main()
