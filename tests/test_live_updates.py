"""Go2 voxel-map updates, independent odometry frames, and repeated floors."""
import math
from pathlib import Path
import unittest
from unittest.mock import patch

import numpy as np

import lidar_mapping as lm


class LiveUpdateTests(unittest.TestCase):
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
