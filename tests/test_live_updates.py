"""Go2 voxel-map updates, independent odometry frames, and repeated floors."""
import math
from pathlib import Path
import unittest

import numpy as np

import lidar_mapping as lm


class LiveUpdateTests(unittest.TestCase):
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
