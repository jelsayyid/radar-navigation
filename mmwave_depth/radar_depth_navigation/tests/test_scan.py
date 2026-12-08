"""Depth -> laser scan: beam layout, a synthetic floor + box scene, REP 117 beams, calibration. No ROS."""
import math
import unittest

import numpy as np

from radar_depth_navigation.obstacles import REASONS, classify, mark_near
from radar_depth_navigation.rays import depth_points, ray_directions
from radar_depth_navigation.scan import beam_angles, beam_counts, beam_states, column_ranges

MOUNT = np.array([0.100, 0.070, 0.190])        # radar_navigation's mount since 2026-11-16, base_footprint
N_EL, N_AZ, AZ_MAX, EL_MAX = 64, 128, 0.8796, 0.5969
AZIMUTH = -AZ_MAX + (np.arange(N_AZ) + 0.5) * 2 * AZ_MAX / N_AZ
ELEVATION = -EL_MAX + (np.arange(N_EL) + 0.5) * 2 * EL_MAX / N_EL
KEPT, FLOOR, OVERHEAD, FAR, ROBOT, NONE, NEAR = range(len(REASONS))


def scene(box_x, box_y, box_top=0.5):
    """Depth map of a level floor and a box face at x = box_x (radar_link), y in box_y, from the
    floor to box_top (base_footprint heights). Rays that hit neither have no return (NaN)."""
    rays = ray_directions(AZIMUTH, ELEVATION).astype(np.float64)
    ux, uy, uz = rays[..., 0], rays[..., 1], rays[..., 2]
    with np.errstate(divide='ignore', invalid='ignore'):
        floor = np.where(uz < 0, -MOUNT[2] / uz, np.inf)
        t = box_x / ux
        y, z = t * uy, MOUNT[2] + t * uz
        box = np.where((y >= box_y[0]) & (y <= box_y[1]) & (z >= 0) & (z <= box_top), t, np.inf)
    depth = np.minimum(floor, box)
    depth[~np.isfinite(depth)] = np.nan
    return depth_points(depth.astype(np.float32), rays.astype(np.float32))


def scan_of(points, min_depth=0.45, range_offset=0.0):
    flat = points.reshape(-1, 3)
    label = classify(flat + MOUNT, MOUNT[:2], 0.15, 1.0, 8.0)
    mark_near(label, flat, min_depth)
    return column_ranges(points, label.reshape(points.shape[:2]), range_offset)


class LayoutTests(unittest.TestCase):
    def test_beams_are_the_columns_counter_clockwise(self):
        angle_min, step, beams = beam_angles(-AZ_MAX, AZ_MAX, N_AZ)
        self.assertEqual(beams, N_AZ)
        self.assertAlmostEqual(step, 2 * AZ_MAX / N_AZ)
        angles = angle_min + np.arange(beams) * step
        np.testing.assert_allclose(angles, -AZIMUTH[::-1], atol=1e-12)
        self.assertAlmostEqual(angles[0], -angles[-1])            # symmetric grid: symmetric scan
        self.assertLess(angles[0], 0)                             # beam 0 is on the right

    def test_column_rays_share_one_horizontal_direction(self):
        rays = ray_directions(AZIMUTH, ELEVATION)
        heading = np.arctan2(rays[..., 1], rays[..., 0])
        np.testing.assert_allclose(heading, np.broadcast_to(-AZIMUTH, heading.shape), atol=1e-6)


class SceneTests(unittest.TestCase):
    def test_box_ahead_and_free_floor_elsewhere(self):
        ranges = scan_of(scene(1.2, (-0.3, 0.3)))
        angles = -AZIMUTH[::-1]
        on_box = np.abs(1.2 * np.tan(angles)) <= 0.3
        self.assertGreater(on_box.sum(), 10)
        # A vertical face: every kept ray of a column is at the same horizontal distance.
        np.testing.assert_allclose(ranges[on_box], 1.2 / np.cos(angles[on_box]), rtol=1e-5)
        self.assertTrue(np.isposinf(ranges[~on_box]).all())        # floor seen, nothing in the band
        self.assertEqual(beam_counts(ranges), dict(obstacle=int(on_box.sum()),
                                                   free=int((~on_box).sum()), unknown=0))

    def test_box_on_the_left_is_at_positive_angles(self):
        ranges = scan_of(scene(1.0, (0.3, 0.8)))
        angles = -AZIMUTH[::-1]
        hit = np.isfinite(ranges)
        self.assertTrue(hit.any())
        self.assertTrue((angles[hit] > 0).all())
        self.assertTrue((np.arange(N_AZ)[hit] > N_AZ // 2).all())  # high beam indices

    def test_low_box_is_floor(self):
        ranges = scan_of(scene(1.2, (-0.3, 0.3), box_top=0.10))  # under the 0.15 m floor cut
        self.assertTrue(np.isposinf(ranges).all())

    def test_near_zone_box_reads_free_when_floor_is_seen(self):
        points = scene(0.35, (-0.1, 0.1))                         # whole face inside the 0.45 m near zone
        ranges = scan_of(points)
        angles = -AZIMUTH[::-1]
        on_box = np.abs(0.35 * np.tan(angles)) <= 0.1
        # Its columns still see floor in front of it (labelled floor), so they read free, as the
        # grid does: the near zone is ignored, not reported.
        self.assertTrue(np.isposinf(ranges[on_box]).all())
        self.assertTrue(np.isfinite(scan_of(points, min_depth=0.0)[on_box]).all())


class BeamTests(unittest.TestCase):
    def setUp(self):
        self.points = np.full((N_EL, N_AZ, 3), np.nan)
        self.label = np.full((N_EL, N_AZ), NONE, dtype=np.uint8)

    def test_nearest_kept_point_wins(self):
        self.points[10, 5], self.label[10, 5] = (2.0, 0.0, 0.3), KEPT
        self.points[20, 5], self.label[20, 5] = (1.5, 0.0, 0.1), KEPT
        self.points[30, 5], self.label[30, 5] = (1.0, 0.0, -0.1), FLOOR   # nearer, but floor
        ranges = column_ranges(self.points, self.label)
        self.assertAlmostEqual(float(ranges[N_AZ - 1 - 5]), 1.5, places=5)

    def test_range_offset_moves_out_along_the_ray(self):
        self.points[10, 7], self.label[10, 7] = (1.0, 0.0, 0.3), KEPT
        ranges = column_ranges(self.points, self.label, range_offset=0.15)
        norm = math.hypot(1.0, 0.3)
        self.assertAlmostEqual(float(ranges[N_AZ - 1 - 7]), (norm + 0.15) / norm, places=5)

    def test_unknown_columns_are_nan(self):
        self.points[3, 9], self.label[3, 9] = (0.3, 0.0, 0.0), NEAR      # only a near-zone return
        self.points[4, 9], self.label[4, 9] = (0.1, 0.0, 0.0), ROBOT     # and the robot itself
        ranges = column_ranges(self.points, self.label)
        self.assertTrue(np.isnan(ranges).all())                           # also the all-NaN columns
        self.assertEqual(beam_counts(ranges), dict(obstacle=0, free=0, unknown=N_AZ))

    def test_overhead_and_far_columns_are_free(self):
        self.points[0, 0], self.label[0, 0] = (2.0, 0.0, 1.5), OVERHEAD
        self.points[0, 1], self.label[0, 1] = (9.0, 0.0, 0.2), FAR
        ranges = column_ranges(self.points, self.label)
        self.assertTrue(np.isposinf(ranges[[N_AZ - 1, N_AZ - 2]]).all())

    def test_shapes_must_match(self):
        with self.assertRaises(ValueError):
            column_ranges(self.points, self.label[:, :-1])
        with self.assertRaises(ValueError):
            column_ranges(self.points.reshape(-1, 3), self.label.ravel())


class ViewerEncodingTests(unittest.TestCase):
    def test_beam_states(self):
        ranges, states, counts, nearest = beam_states([2.5, float('inf'), float('nan'), 1.23456, float('-inf')])
        self.assertEqual(ranges, [2.5, None, None, 1.235, None])
        self.assertEqual(states, 'ofuou')
        self.assertEqual(counts, dict(obstacle=2, free=1, unknown=2))
        self.assertEqual(nearest, 3)
        self.assertIsNone(beam_states([float('inf')] * 3)[3])


if __name__ == '__main__':
    unittest.main()
