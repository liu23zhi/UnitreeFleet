"""Estimated coordinate frames can be previewed without becoming calibrated poses."""
import json
import math
from pathlib import Path
import unittest
from unittest.mock import patch

import numpy as np

import lidar_mapping as lm


class PlanarPreviewTests(unittest.TestCase):
    def test_archived_floor_dominated_pair_offers_only_reviewable_positions(self):
        f = (Path(__file__).parent / 'testdata' / 'pointcloud_archive' / 'live-20261129-131922')
        devices = json.loads((f/'metadata.json').read_text())['devices']
        names = ('学校的', '宇凡的')
        clouds = [lm.PointCloudMap.from_pcd(f/devices[n]['file']).snapshot() for n in names]
        centers = [devices[n]['robot_center'] for n in names]
        result = lm.estimate_planar_preview(*clouds, robot_centers=centers)
        self.assertTrue(result.provisional)
        self.assertEqual(result.reason, 'underconstrained')
        self.assertTrue(1 <= len(result.poses) <= 4)
        for pose in result.poses:
            self.assertTrue(np.isfinite(pose).all())
            self.assertTrue(lm.go2_centers_separated(pose, *centers))

    def test_weak_single_candidate_is_reciprocal_verified(self):
        forward = (0.3, -0.4, 0.0, 0.2)
        centers = ((0.0, 0.0, 0.3), (0.5, 0.0, 0.3))

        def raw(source, target, *, robot_centers=None, review_seeds=None,
                diagnostics=None):
            if diagnostics is not None:
                diagnostics["weak_poses"] = (forward,)
            return (forward,)

        with patch.object(lm, "_estimate_planar_candidates_raw", side_effect=raw), \
                patch.object(lm, "_reciprocal_multi_candidate",
                             return_value=forward) as reciprocal, \
                patch.object(lm, "_unstable_visibility_singleton", return_value=False), \
                patch("lidar_relief.suggest", return_value=(forward,)):
            result = lm.estimate_planar_preview(
                np.zeros((1, 3)), np.ones((1, 3)), robot_centers=centers)

        self.assertEqual(result.poses, (forward,))
        self.assertTrue(result.reciprocal)
        reciprocal.assert_called_once()

    def test_non_reciprocal_weak_candidate_is_marked_weak(self):
        forward = (0.3, -0.4, 0.0, 0.2)
        centers = ((0.0, 0.0, 0.3), (0.5, 0.0, 0.3))

        def raw(source, target, *, robot_centers=None, review_seeds=None,
                diagnostics=None):
            if diagnostics is not None:
                diagnostics["weak_poses"] = (forward,)
            return (forward,)

        with patch.object(lm, "_estimate_planar_candidates_raw", side_effect=raw), \
                patch.object(lm, "_reciprocal_multi_candidate", return_value=None), \
                patch.object(lm, "_unstable_visibility_singleton", return_value=False), \
                patch("lidar_relief.suggest", return_value=(forward,)):
            result = lm.estimate_planar_preview(
                np.zeros((1, 3)), np.ones((1, 3)), robot_centers=centers)

        self.assertEqual(result.poses, (forward,))
        self.assertFalse(result.reciprocal)
        self.assertEqual(result.weak_poses, (forward,))

    def test_reciprocal_coarse_candidate_is_marked_for_user_confirmation(self):
        forward = (0.3, -0.4, 0.0, 0.2)
        centers = ((0.0, 0.0, 0.3), (0.5, 0.0, 0.3))

        def raw(source, target, *, robot_centers=None, review_seeds=None,
                diagnostics=None):
            if diagnostics is not None:
                diagnostics["reciprocal_coarse_poses"] = (forward,)
            return (forward,)

        with patch.object(lm, "_estimate_planar_candidates_raw", side_effect=raw), \
                patch.object(lm, "_reciprocal_multi_candidate") as strict, \
                patch.object(lm, "_unstable_visibility_singleton", return_value=False), \
                patch("lidar_relief.suggest", return_value=(forward,)):
            result = lm.estimate_planar_preview(
                np.zeros((1, 3)), np.ones((1, 3)), robot_centers=centers)

        self.assertEqual(result.poses, (forward,))
        self.assertTrue(result.reciprocal)
        strict.assert_not_called()

    def test_constrained_single_candidate_does_not_rerun_reverse_check(self):
        forward = (0.3, -0.4, 0.0, 0.2)
        centers = ((0.0, 0.0, 0.3), (0.5, 0.0, 0.3))

        def raw(source, target, *, robot_centers=None, review_seeds=None,
                diagnostics=None):
            if diagnostics is not None:
                diagnostics["weak_poses"] = ()
            return (forward,)

        with patch.object(lm, "_estimate_planar_candidates_raw", side_effect=raw), \
                patch.object(lm, "_reciprocal_multi_candidate") as reciprocal, \
                patch.object(lm, "_unstable_visibility_singleton", return_value=False), \
                patch("lidar_relief.suggest", return_value=(forward,)):
            result = lm.estimate_planar_preview(
                np.zeros((1, 3)), np.ones((1, 3)), robot_centers=centers)

        self.assertEqual(result.poses, (forward,))
        self.assertFalse(result.reciprocal)
        reciprocal.assert_not_called()

    def test_floor_only_or_empty_has_no_metric_preview(self):
        rng = np.random.default_rng(502)
        floor = np.column_stack((rng.uniform(-2., 2., (600, 2)), np.zeros(600)))
        for a, b in ((np.empty((0, 3)), floor), (floor, floor.copy())):
            with self.subTest(size=len(a)):
                self.assertEqual(lm.estimate_planar_preview(a, b).poses, ())
