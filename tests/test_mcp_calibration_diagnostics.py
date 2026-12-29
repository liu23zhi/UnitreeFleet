"""Synthetic, clock-driven calibration checks. No device, UI or network."""
import asyncio
import math
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

import mcp_fleet
from fleet_mcp import ToolError
from lidar_mapping import PlanarPosePreview, recent_raised_cell_count


def _raised_grid(n, start=0):
    return [[2. + .2 * (i % 10), 1. + .2 * (i // 10), .3 + .1 * (i % 3)]
            for i in range(start, start + n)]


class CalibrationDiagnosticsTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.now = 10.
        self.ids = ("leader", "wing")
        self.tickets = {rid: SimpleNamespace(connection=object()) for rid in self.ids}
        self.detached = 0
        self.grid_size = 40
        self.floor = [[20. + .1 * i, 0., 0.] for i in range(1000)]

    def emit(self, points, *, delay=.1, dx=0., yaw=179.8):
        self.now += delay
        center = (dx, 0., .3)
        meta = SimpleNamespace(connection=self.tickets[self.rid].connection,
                               captured_monotonic=self.now, received_monotonic=self.now,
                               robot_center=center, frame_id="odom",
                               pose=(*center, math.radians(yaw)))
        self.callback(np.asarray(points), meta)

    def capture(self):
        # A dense baseline must not contribute to the new evidence.
        self.emit(_raised_grid(200, start=100))
        self.emit(self.floor + _raised_grid(self.grid_size), dx=.012, yaw=-179.7)
        for _ in range(8):
            self.emit(self.floor[:1])

    async def _attach_lidar_preview(self, rid, callback):
        self.rid, self.callback = rid, callback
        self.capture()

    async def _detach_lidar_preview(self, rid, callback):
        self.detached += 1

    def motion_context_current(self, tickets):
        return tickets is self.tickets

    async def sleep(self, dt):
        self.now += dt
        self.assertLess(self.now, 120.)

    async def calibrate(self, *, budget=0.1, capture_ms=None):
        clock = SimpleNamespace(monotonic=lambda: self.now)
        scheduler = SimpleNamespace(sleep=self.sleep, to_thread=asyncio.to_thread)
        fit = PlanarPosePreview(((0., -.7, 0., 0.),), reciprocal=True)
        with (patch.multiple(mcp_fleet, time=clock, asyncio=scheduler, _AUTO_CORRECTION_CAPTURE_S=budget),
              patch.object(mcp_fleet, "estimate_planar_preview", return_value=fit)):
            _, _, report = await mcp_fleet._calibrate(
                self, self.ids, self.tickets, capture_ms=capture_ms)
            return report["samples"]

    def test_raised_cells_filter_low_near_and_stacked_points(self):
        points = np.array([[1.05, 0., .8], [1.1, 0., .1], [1.2, 0., .5],
                           [1.2, 0., .8], [1.7, 0., .3]])
        self.assertEqual(recent_raised_cell_count(points, (0., 0., .3)), 2)
        self.assertEqual(points[2, 2], .5)

    async def test_sparse_view_waits_until_new_structure_arrives(self):
        async def append_structure(_):
            self.emit(_raised_grid(20, start=40))

        self.sleep = append_structure
        samples = await self.calibrate(budget=4.5)
        self.assertEqual(self.detached, 4)
        self.assertEqual(len(samples), 4)
        for sample in samples:
            self.assertEqual(sample["valid_frames"], 11)
            self.assertEqual(sample["new_points"], 1060)
            self.assertEqual(sample["raised_cells"], 60)
            self.assertAlmostEqual(sample["max_center_shift_m"], .012)
            self.assertAlmostEqual(sample["max_yaw_delta_deg"], .5)
            self.assertNotIn("pose", sample)
            self.assertNotIn("center", sample)

    async def test_deadline_keeps_sparse_view_and_projection_is_cached_off_loop(self):
        loop_thread = threading.get_ident()
        threads = []

        def count(*args):
            threads.append(threading.get_ident())
            return recent_raised_cell_count(*args)

        with patch("lidar_mapping.recent_raised_cell_count", side_effect=count):
            samples = await self.calibrate()
        self.assertEqual([s["raised_cells"] for s in samples], [40] * 4)
        self.assertEqual(len(threads), 4)
        self.assertNotIn(loop_thread, threads)

    async def test_explicit_budget_is_not_cut_short_by_dense_points(self):
        self.grid_size = 80

        async def hold_until_deadline(_):
            self.emit(self.floor[:1], delay=.25)

        self.sleep = hold_until_deadline
        samples = await self.calibrate(capture_ms=4500)
        for sample in samples:
            self.assertEqual(sample["raised_cells"], 80)
            self.assertGreaterEqual(sample["span_s"], 4.5)

    async def test_worker_delay_cannot_revalidate_a_stale_snapshot(self):
        self.grid_size = 80
        def slow_count(*args):
            self.now += 1.
            return recent_raised_cell_count(*args)

        with (patch("lidar_mapping.recent_raised_cell_count", side_effect=slow_count),
              self.assertRaisesRegex(ToolError, "最新点云已过期")):
            await self.calibrate()
        self.assertEqual(self.detached, 1)

    async def test_gap_during_projection_invalidates_snapshot_and_restarts_statistics(self):
        self.grid_size = 80
        scheduler = asyncio.to_thread
        interrupted = False

        async def project(fn, *args, **kwargs):
            nonlocal interrupted
            if not interrupted and fn is recent_raised_cell_count:
                interrupted = True
                self.emit([[0., 0., 0.]], delay=1.1)
                self.emit(_raised_grid(43), dx=.004, yaw=179.5)
                for _ in range(8):
                    self.emit([[0., 0., 0.]])
            return await scheduler(fn, *args, **kwargs)

        with patch.object(asyncio, "to_thread", side_effect=project):
            samples = await self.calibrate()
        first = samples[0]
        self.assertEqual(first["gaps"], 1)
        self.assertEqual(first["new_points"], 43)
        self.assertEqual(first["raised_cells"], 43)
        self.assertEqual(first["max_center_shift_m"], .004)
        self.assertAlmostEqual(first["max_yaw_delta_deg"], .3)

    async def test_unstable_window_reports_triggering_excursion_without_pose(self):
        original = self.capture

        def unstable():
            original()
            self.emit([[0., 0., 0.]], dx=.03, yaw=-178.)
            self.emit([[0., 0., 0.]])

        self.capture = unstable
        with self.assertRaises(ToolError) as caught:
            await self.calibrate()
        message = str(caught.exception)
        self.assertIn("采集时设备移动或坐标系已变化", message)
        self.assertIn("离地格 40", message)
        self.assertIn("0.0300 m", message)
        self.assertIn("2.200°", message)
        self.assertNotIn("179.8", message)
        self.assertEqual(self.detached, 1)
