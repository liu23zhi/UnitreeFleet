"""Go2 voxel-map updates, independent odometry frames, and repeated floors."""
import math
from pathlib import Path
import unittest
from unittest.mock import patch

import numpy as np

import lidar_mapping as lm


def _odometry_views(world_clouds, angle_deg):
    """Two independent odometry origins observing robots 72 cm apart."""
    turns = (math.radians(angle_deg), math.radians(15))
    offsets = ((.2, -.1, .04), (-.15, .2, -.03))
    bodies = ((0., .72, .35), (0., 0., .35))
    clouds, centers = [], []
    for cloud, center, yaw, offset in zip(world_clouds, bodies, turns, offsets):
        c, s = math.cos(yaw), math.sin(yaw)
        rotation = np.array(((c, -s, 0.), (s, c, 0.), (0., 0., 1.)))
        clouds.append(cloud @ rotation.T + offset)
        centers.append(rotation @ center + offset)
    # This expected body location is used only in assertions.
    return clouds, centers, rotation @ bodies[0] + offsets[1], turns[1] - turns[0]


def _cropped_repeats(count, *, unique_anchor=False, seed=0, spacing=1.4, noise=.004, missing=0.):
    rng = np.random.default_rng(seed)
    module = rng.uniform((1.9, -.33, .32), (3.1, .33, .56), (35, 3))
    row = [module + (0., spacing * (i - count / 2), 0.) for i in range(count + 1)]
    # The two sensors miss opposite ends. Shifting by one object would match
    # both views almost perfectly but would put the follower on the wrong side.
    views = (np.vstack(row[1:]), np.vstack(row[:-1]))
    if unique_anchor:
        anchor = rng.uniform((-2., 2., .4), (-.8, 3., 1.6), (55, 3))
        views = [np.vstack((v, anchor)) for v in views]
    views = [v + rng.normal(0., noise, v.shape) for v in views]
    drop = np.random.default_rng(seed + 412)
    return [v[drop.random(len(v)) >= missing] for v in views]


class LiveUpdateTests(unittest.TestCase):
    def _check_known_transform(self, views, angle):
        clouds, centers, expected, yaw = _odometry_views(views, angle)
        result = lm.estimate_planar_preview(recent_points=clouds, robot_centers=centers)
        self.assertTrue(result.reciprocal, result.reason)
        pose, = result.poses
        measured = lm.transform_points([centers[0]], pose)[0]
        self.assertLess(math.dist(measured, expected), .05)
        self.assertLess(abs(math.remainder(pose[3] - yaw, math.tau)), math.radians(2))

    def test_independent_sparse_views_with_occlusion_and_different_headings(self):
        segments = [(-3, -2, -1, -3), (-2, 1.5, -2, 2.5), (-2, 2.5, 2., 2.5),
                    (2., 2.5, 2., 1.7), (3., .7, 3., -.3), (1.7, -2, 2., -1.)]
        for seed, angle in enumerate((0, 59, -121, 179)):
            rng = np.random.default_rng(seed)
            views = []
            for side in (-1, 1):
                parts = []
                for x, y, u, v in segments:
                    a = rng.uniform(0., 1., 18)
                    parts.append(np.column_stack((x + a * (u - x), y + a * (v - y),
                                                  rng.uniform(.25, 1., len(a)))))
                points = np.vstack(parts)
                points = points[(rng.random(len(points)) < .8) & (side * points[:, 0] < 2.6)]
                views.append(points + rng.normal(0., .008, points.shape))
            with self.subTest(angle=angle):
                self._check_known_transform(views, angle)

    def test_reciprocal_periodic_crop_cannot_certify_an_alias(self):
        for count, angle in ((2, 0), (3, 59), (5, 179)):
            clouds, centers, _, _ = _odometry_views(_cropped_repeats(count), angle)
            for step in (1, -1):
                with self.subTest(count=count, direction=step):
                    result = lm.estimate_planar_preview(recent_points=clouds[::step],
                                                        robot_centers=centers[::step])
                    self.assertFalse(result.poses)
                    self.assertFalse(result.reciprocal)
                    self.assertIn("重复结构", result.reason)

    def test_repeated_objects_with_shared_unique_anchor_still_align(self):
        self._check_known_transform(_cropped_repeats(4, unique_anchor=True), 59)

    def test_unmatched_anchor_or_missing_returns_cannot_hide_a_periodic_match(self):
        # A wrong fit can align the two repeated objects while leaving the
        # distinctive third object out of its overlap altogether.
        for seed, spacing, anchor, noise, missing in (
                (23, 1.66, True, .004, 0.), (26, 1.49, True, .012, .05),
                (27, 1.66, False, .02, .10), (28, 1.15, False, .02, .10)):
            views = _cropped_repeats(2, seed=seed, spacing=spacing, unique_anchor=anchor,
                                     noise=noise, missing=missing)
            clouds, centers, _, _ = _odometry_views(views, (seed * 29) % 360)
            with self.subTest(seed=seed):
                result = lm.estimate_planar_preview(recent_points=clouds, robot_centers=centers)
                self.assertFalse(result.poses)
                self.assertIn("重复结构", result.reason)

    def test_rotated_repeats_must_agree_on_the_direction_of_the_row(self):
        # Both independent fits can rotate by about 15 degrees to partially
        # match a third object. The within-view repeat directions contradict it.
        for missing in (0., .03, .05):
            views = _cropped_repeats(2, seed=131, spacing=1.29, unique_anchor=True,
                                     noise=.02, missing=missing)
            clouds, centers, _, _ = _odometry_views(views, -106)
            with self.subTest(missing=missing):
                result = lm.estimate_planar_preview(recent_points=clouds, robot_centers=centers)
                self.assertFalse(result.poses)
                self.assertIn("重复结构", result.reason)

    def test_dense_corner_uses_spatial_coverage_and_not_a_repeating_pitch(self):
        # The larger corners contain more than 256 projected cells. Index
        # subsampling can bias both directions by 15 cm despite 2 mm closure.
        for seed, side, angle in ((0, 1.3, 0), (0, 1.6, 0), (3, 1.6, 111), (5, 2., 185)):
            with self.subTest(seed=seed, side=side, angle=angle):
                rng = np.random.default_rng(seed)
                points = rng.uniform((2., 2., .25), (2. + side, 2. + side, 1.05), (1400, 3))
                corner = points[(points[:, 0] < 2. + side / 2) | (points[:, 1] < 2. + side / 2)]
                views = [corner + rng.normal(0., .004, corner.shape) for _ in range(2)]
                self._check_known_transform(views, angle)

    def test_dense_corner_with_independent_missing_returns(self):
        for seed in (50, 57):
            with self.subTest(seed=seed):
                rng = np.random.default_rng(seed)
                points = rng.uniform((2., 2., .25), (3.85, 3.85, 1.05), (1400, 3))
                corner = points[(points[:, 0] < 2.925) | (points[:, 1] < 2.925)]
                views = [corner + rng.normal(0., .004, corner.shape) for _ in range(2)]
                drop = np.random.default_rng(seed + 412)
                views = [v[drop.random(len(v)) >= .06] for v in views]
                self._check_known_transform(views, (seed * 29) % 360)

    def test_dense_refinement_cannot_jump_to_a_new_mode_or_break_closure(self):
        points = np.random.default_rng(14).uniform((2., 2., .3), (6., 6., .8), (1000, 3))
        initial = (0., 0., 0., 0.)
        for dx, reason in ((.12, "精化"), (.08, "回环")):
            with (self.subTest(dx=dx),
                  patch.object(lm, "_registration_seeds", return_value=([(0., 0., 0.)], 0.)),
                  patch.object(lm, "_fit_recent_structure",
                               side_effect=[initial, initial, (dx, 0., 0., 0.), initial]),
                  patch.object(lm, "_registration_overlap", return_value=1.)):
                result = lm.estimate_planar_preview(recent_points=(points, points),
                                                    robot_centers=((0., 0., .3), (.75, 0., .3)))
                self.assertFalse(result.poses)
                self.assertIn(reason, result.reason)

    def test_packet_order_cannot_change_the_measured_formation(self):
        path = Path(__file__).parent / "testdata/pointcloud/20261229-updates.npz"
        with np.load(path) as data:
            clouds = [data[f"points0{i}"] for i in (1, 0)]
            centers = [data[f"pose0{i}"][:3] for i in (1, 0)]
        pose = lm.estimate_recent_planar_pose(*clouds, centers)
        self.assertIsNotNone(pose)
        rng = np.random.default_rng(3)
        shuffled = [rng.permutation(cloud) for cloud in clouds]
        np.testing.assert_allclose(lm.estimate_recent_planar_pose(*shuffled, centers), pose, atol=1e-9)

    def test_sparse_and_low_overlap_views_provide_rejection_stage(self):
        path = Path(__file__).parent / "testdata/pointcloud/20261229-updates.npz"
        with np.load(path) as data:
            clouds = [data[f"points3{i}"] for i in (1, 0)]
            centers = [data[f"pose3{i}"][:3] for i in (1, 0)]
        with self.assertLogs(lm.logger, level="INFO") as captured:
            weak = lm.estimate_planar_preview(recent_points=clouds, robot_centers=centers)
            sparse = lm.estimate_planar_preview(
                recent_points=(clouds[0], clouds[1][:10]), robot_centers=centers)
        self.assertFalse(weak.poses or sparse.poses)
        self.assertFalse(weak.reciprocal or sparse.reciprocal)
        self.assertIn("重叠评分不足", weak.reason)
        self.assertIn("基准机有效离地点不足", sparse.reason)
        self.assertIn("基准机有效离地点不足", captured.output[-1])

    def test_competing_recent_fits_do_not_become_a_unique_pose(self):
        points = np.random.default_rng(4).uniform((3., 3., .3), (6., 6., .8), (100, 3))
        with (patch.object(lm, "_registration_seeds", return_value=([(0., 0., 0.)] * 2, 0.)),
              patch.object(lm, "_fit_recent_structure",
                           side_effect=[(0., .7, 0., 0.), (0., -.7, 0., 0.)]),
              patch.object(lm, "_registration_overlap", side_effect=[.71, .69])):
            rejected = lm.estimate_planar_preview(
                recent_points=(points, points), robot_centers=[(0., 0., .3)] * 2)
        self.assertFalse(rejected.poses)
        self.assertIn("互相冲突", rejected.reason)

    def test_rotation_pivoting_on_one_center_must_also_close_at_the_other(self):
        # A 1.8 degree error pivoting about the first body moves the second
        # center by over 6 cm. Checking only one center accepts a bad round trip.
        points = np.random.default_rng(4).uniform((3., 3., .3), (6., 6., .8), (100, 3))
        centers = ((0., 0., .3), (2., 0., .3))
        with (patch.object(lm, "_registration_seeds", return_value=([(0., 0., 0.)], 0.)),
              patch.object(lm, "_fit_recent_structure",
                           side_effect=[(0., 0., 0., 0.), (0., 0., 0., math.radians(1.8))]),
              patch.object(lm, "_registration_overlap", return_value=1.)):
            rejected = lm.estimate_planar_preview(recent_points=(points, points), robot_centers=centers)
        self.assertFalse(rejected.poses)
        self.assertIn("双向回环偏差过大", rejected.reason)

    def test_stationary_windows_find_the_same_side_of_the_reference(self):
        # 10 or 16 frames, retaining only exact XYZ additions since the first
        # one. The dogs faced the same boards, 1 left of 0.
        path = Path(__file__).parent / "testdata/pointcloud/20261229-updates.npz"
        with np.load(path) as data:
            for window in (0, 1, 2, 3):
                with self.subTest(window=window):
                    clouds = [data[f"points{window}{i}"] for i in (1, 0)]
                    src, ref = [data[f"pose{window}{i}"] for i in (1, 0)]
                    pose = lm.estimate_recent_planar_pose(*clouds, (src[:3], ref[:3]))
                    if window == 3:  # insufficient common structure in this capture
                        self.assertIsNone(pose)
                        continue
                    self.assertIsNotNone(pose)
                    x, y, _ = lm.transform_points([src[:3]], pose)[0] - ref[:3]
                    c, s = math.cos(ref[3]), math.sin(ref[3])
                    self.assertLess(abs(c * x + s * y), .15)
                    self.assertTrue(.55 < -s * x + c * y < .80)
                    self.assertLess(abs(math.remainder(src[3] + pose[3] - ref[3], math.tau)),
                                    math.radians(8))

    def test_a_single_wall_or_floor_cannot_establish_a_pose(self):
        wall = np.array([(x, 1.5, z) for x in np.arange(-3., 3., .05)
                         for z in (.25, .35, .45)])
        floor = np.array([(x, y, 0.) for x in np.arange(-3., 3., .1)
                          for y in np.arange(-2., 2., .1)])
        for points in (wall, floor, floor + [0., 0., .5]):
            self.assertIsNone(lm.estimate_recent_planar_pose(
                points, points + [0., .75, 0.], ((0., 0., .31), (0., 0., .31))))

    def test_replayed_cells_are_not_new_structure(self):
        cloud = lm.PointCloudMap.full_resolution()
        cloud.add_frame([[1, 0, .5], [2, 0, .4]])
        cloud.add_frame([[2, 0, .4], [1, -0., .5], [2, 0, .6]])
        cloud.add_frame([[2, 0, .6]])
        np.testing.assert_array_equal(cloud.recent_points(), [[2, 0, .6]])
        self.assertEqual(cloud.point_count, 3)
