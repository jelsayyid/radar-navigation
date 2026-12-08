"""Obstacle filter: transforms, per-point reasons, and a synthetic floor + box scene. No ROS."""
import math
import unittest

import numpy as np

from radar_depth_navigation.obstacles import (FOOTPRINT, REASONS, classify, counts, mark_near,
                                              one_per_voxel, rotation_matrix, to_base)
from radar_depth_navigation.rays import depth_points, ray_directions

MOUNT = np.array([0.100, 0.070, 0.190])        # radar_navigation's mount since 2026-11-16, base_footprint
N_EL, N_AZ, AZ_MAX, EL_MAX, BIN = 64, 128, 0.8796, 0.5969, 0.1728508
AZIMUTH = -AZ_MAX + (np.arange(N_AZ) + 0.5) * 2 * AZ_MAX / N_AZ
ELEVATION = -EL_MAX + (np.arange(N_EL) + 0.5) * 2 * EL_MAX / N_EL
KEPT, FLOOR, OVERHEAD, FAR, ROBOT, NONE, NEAR = range(len(REASONS))


def label_of(point, **kw):
    args = dict(sensor_xy=MOUNT[:2], min_height=0.10, max_height=1.0, max_range=8.0)
    args.update(kw)
    return int(classify(np.array([point], dtype=float), **args)[0])


class TransformTests(unittest.TestCase):
    def test_rotation_and_translation(self):
        np.testing.assert_allclose(rotation_matrix(0, 0, 0, 1), np.eye(3))
        yaw90 = rotation_matrix(0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4))
        np.testing.assert_allclose(yaw90 @ [1, 0, 0], [0, 1, 0], atol=1e-12)
        np.testing.assert_allclose(to_base([[1.0, 0, 0]], np.eye(3), MOUNT), [[1.10, 0.07, 0.19]])
        np.testing.assert_allclose(to_base([[1.0, 0, 0]], yaw90, MOUNT), [[0.10, 1.07, 0.19]])


class ClassifyTests(unittest.TestCase):
    def test_each_reason(self):
        self.assertEqual(label_of([1.2, 0.0, 0.30]), KEPT)
        self.assertEqual(label_of([1.2, 0.0, 0.05]), FLOOR)
        self.assertEqual(label_of([1.2, 0.0, -0.20]), FLOOR)        # below the floor plane
        self.assertEqual(label_of([1.2, 0.0, 1.40]), OVERHEAD)
        self.assertEqual(label_of([9.0, 0.0, 0.30]), FAR)
        self.assertEqual(label_of([0.10, 0.0, 0.15]), ROBOT)        # inside the outline
        self.assertEqual(label_of([FOOTPRINT[1] + 0.04, 0.0, 0.15]), ROBOT)   # within the margin
        self.assertEqual(label_of([FOOTPRINT[1] + 0.06, 0.0, 0.15]), KEPT)
        self.assertEqual(label_of([math.nan] * 3), NONE)

    def test_counts_cover_every_point(self):
        label = classify(np.array([[1.2, 0, .3], [1.2, 0, 0], [math.nan] * 3]), MOUNT[:2], .1, 1., 8.)
        self.assertEqual(counts(label), dict(kept=1, floor=1, overhead=0, far=0, robot=0, no_return=1, near=0))

    def test_flat_floor_and_a_box_through_the_ray_grid(self):
        # Rays from the radar hit the floor (z = 0) or a box face 1.0 m ahead of the radar,
        # 0.4 m wide and 0.3 m tall. Depths are rounded to the model's bin centres.
        rays = ray_directions(AZIMUTH, ELEVATION)
        down = rays[..., 2] < 0
        to_floor = np.where(down, MOUNT[2] / np.where(down, -rays[..., 2], 1), np.inf)
        to_box = 1.0 / rays[..., 0]
        hit_box = to_box * rays[..., 1] + MOUNT[1]
        box_z = MOUNT[2] + to_box * rays[..., 2]
        on_box = (np.abs(hit_box - MOUNT[1]) <= 0.2) & (box_z >= 0) & (box_z <= 0.3) & (to_box < to_floor)
        depth = np.where(on_box, to_box, to_floor)
        depth[~np.isfinite(depth) | (depth > 64 * BIN)] = np.nan   # no return within range
        depth = (np.floor(depth / BIN) + 0.5) * BIN
        label = classify(to_base(depth_points(depth, rays), np.eye(3), MOUNT), MOUNT[:2], 0.10, 1.0, 8.0)
        floor_only = ~on_box & np.isfinite(depth)
        self.assertFalse(np.any(label[floor_only] == KEPT))         # no floor ray becomes an obstacle
        self.assertTrue(np.all(np.isin(label[floor_only], (FLOOR, FAR))))   # far floor: beyond 8 m
        kept = to_base(depth_points(depth, rays), np.eye(3), MOUNT)[label == KEPT]
        self.assertGreater(len(kept), 20)                           # the box's upper part survives
        self.assertTrue(np.all(np.abs(kept[:, 0] - 1.15) < BIN))    # at the box: 1.0 m ahead of the radar
        self.assertTrue(np.all(kept[:, 2] >= 0.10) and np.all(kept[:, 2] <= 0.3 + BIN))


class NearTests(unittest.TestCase):
    def test_would_be_obstacles_near_the_radar_are_ignored(self):
        # Radar-frame points: an obstacle 0.30 m ahead, the floor 0.30 m away, an obstacle 0.60 m
        # ahead, and a ray with no return.
        sensor = np.array([[0.30, 0.0, 0.0], [0.25, 0.0, -0.17], [0.60, 0.0, 0.0], [math.nan] * 3])
        label = classify(to_base(sensor, np.eye(3), MOUNT), MOUNT[:2], 0.15, 1.0, 8.0)
        self.assertEqual(label.tolist(), [KEPT, FLOOR, KEPT, NONE])
        self.assertEqual(mark_near(label.copy(), sensor, 0.0).tolist(), [KEPT, FLOOR, KEPT, NONE])
        self.assertEqual(mark_near(label, sensor, 0.45).tolist(), [NEAR, FLOOR, KEPT, NONE])
        self.assertEqual(counts(label)['near'], 1)


class VoxelTests(unittest.TestCase):
    def test_one_point_per_voxel(self):
        points = np.array([[0.01, 0.01, 0.01], [0.04, 0.02, 0.03], [0.06, 0.0, 0.0], [-0.01, 0, 0]])
        self.assertEqual(one_per_voxel(points, 0.05).tolist(), [0, 2, 3])   # first two share a cube
        self.assertEqual(one_per_voxel(points, 0).tolist(), [0, 1, 2, 3])
        self.assertEqual(len(one_per_voxel(np.zeros((0, 3)), 0.05)), 0)


if __name__ == '__main__':
    unittest.main()
