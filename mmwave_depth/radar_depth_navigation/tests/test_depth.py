"""Learned-depth node helpers: ray geometry, bundle checks. No ROS, onnxruntime or hardware."""
import json
import math
import os
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from radar_depth_navigation.bundle import bundle_path, load_module, profile_mismatches
from radar_depth_navigation.rays import depth_points, ray_directions, summary

# The exported model's grid (model.json "grid"): 64 elevation x 128 azimuth rays.
N_EL, N_AZ, AZ_MAX, EL_MAX = 64, 128, 0.8796, 0.5969
AZIMUTH = -AZ_MAX + (np.arange(N_AZ) + 0.5) * 2 * AZ_MAX / N_AZ
ELEVATION = -EL_MAX + (np.arange(N_EL) + 0.5) * 2 * EL_MAX / N_EL
# Model bundles kept next to this package (~/mmwave_depth/<bundle>/); none in CI.
BUNDLES = sorted(str(p.parent) for p in Path(__file__).resolve().parents[2].glob('*/mmwave_depth.py'))
PROFILE = dict(name='A', device='AWR1843', frequency=77.0, idle_time=66.0, adc_start_time=5.7,
               ramp_end_time=59.0, tx_start_time=1.0, freq_slope=67.75, adc_samples=256,
               sample_rate=5000, frame_length=64, frame_period=49.85, details='see files')


def camera_points(depth, azimuth, elevation):
    """The bundle's MmwaveDepth.points() formula: camera axes x right, y down, z forward."""
    tan_az, tan_el = np.tan(azimuth)[None, :], np.tan(elevation)[:, None]
    z = depth / np.sqrt(1.0 + tan_az ** 2 + tan_el ** 2)
    return np.stack([z * tan_az, z * tan_el, z], axis=-1)


class RayTests(unittest.TestCase):
    def test_boresight_and_unit_length(self):
        rays = ray_directions([0.0], [0.0])
        np.testing.assert_allclose(rays[0, 0], (1, 0, 0), atol=1e-7)
        rays = ray_directions(AZIMUTH, ELEVATION)
        self.assertEqual(rays.shape, (N_EL, N_AZ, 3))
        self.assertEqual(rays.dtype, np.float32)
        np.testing.assert_allclose(np.linalg.norm(rays, axis=-1), 1, atol=1e-6)

    def test_image_layout_in_ros_axes(self):
        rays = ray_directions(AZIMUTH, ELEVATION)
        self.assertTrue(np.all(rays[..., 0] > 0))           # every ray points forward
        self.assertTrue(np.all(rays[:, :N_AZ // 2, 1] > 0))   # left half of the image -> +y (left)
        self.assertTrue(np.all(rays[:, N_AZ // 2:, 1] < 0))
        self.assertTrue(np.all(rays[:N_EL // 2, :, 2] > 0))   # top half of the image -> +z (up)
        self.assertTrue(np.all(rays[N_EL // 2:, :, 2] < 0))
        # A ray 30 deg to the right and 10 deg down, as azimuth/elevation define them.
        ray = ray_directions([math.radians(30)], [math.radians(10)])[0, 0]
        self.assertAlmostEqual(math.degrees(math.atan2(-ray[1], ray[0])), 30, places=4)
        self.assertAlmostEqual(math.degrees(math.atan2(-ray[2], ray[0])), 10, places=4)

    def test_points_match_camera_formula_converted_to_ros_axes(self):
        rng = np.random.default_rng(0)
        depth = rng.uniform(0.2, 11, (N_EL, N_AZ)).astype(np.float32)
        depth[rng.random((N_EL, N_AZ)) < 0.3] = np.nan
        points = depth_points(depth, ray_directions(AZIMUTH, ELEVATION))
        cam = camera_points(depth.astype(np.float64), AZIMUTH, ELEVATION)
        expected = np.stack([cam[..., 2], -cam[..., 0], -cam[..., 1]], axis=-1)
        self.assertEqual(points.shape, (N_EL, N_AZ, 3))
        np.testing.assert_allclose(points, expected, rtol=1e-5, atol=1e-5)   # NaN where NaN
        hit = np.isfinite(depth)
        np.testing.assert_allclose(np.linalg.norm(points[hit], axis=-1), depth[hit], rtol=1e-5)

    def test_shape_mismatch_is_rejected(self):
        with self.assertRaises(ValueError):
            depth_points(np.ones((2, 3)), ray_directions(np.zeros(3), np.zeros(3)))

    def test_summary(self):
        self.assertEqual(summary(np.full((2, 2), np.nan)), dict(returns=0.0, median_m=None, nearest_m=None))
        self.assertEqual(summary(np.array([[1.0, np.nan], [3.0, 2.0]])),
                         dict(returns=0.75, median_m=2.0, nearest_m=1.0))

    @unittest.skipUnless(BUNDLES, 'no model bundle next to this package')
    def test_points_match_each_bundles_own_runner(self):
        for bundle in BUNDLES:
            with self.subTest(bundle=os.path.basename(bundle)):
                runner = load_module(bundle, 'mmwave_depth')  # numpy only until a model is built
                with open(os.path.join(bundle, 'model.json')) as f:
                    grid = json.load(f)['grid']
                n_el, n_az = grid['n_el'], grid['n_az']
                d_az = (grid['az_max_rad'] - grid['az_min_rad']) / n_az
                d_el = (grid['el_max_rad'] - grid['el_min_rad']) / n_el
                azimuth = grid['az_min_rad'] + (np.arange(n_az) + 0.5) * d_az
                elevation = grid['el_min_rad'] + (np.arange(n_el) + 0.5) * d_el
                depth = np.random.default_rng(1).uniform(0.2, 11, (n_el, n_az)).astype(np.float32)
                depth[::7, ::5] = np.nan
                cam = runner.MmwaveDepth.points(SimpleNamespace(azimuth=azimuth, elevation=elevation), depth)
                points = depth_points(depth, ray_directions(azimuth, elevation))
                hit = np.isfinite(depth)
                np.testing.assert_allclose(points[hit], np.stack([cam[:, 2], -cam[:, 0], -cam[:, 1]], -1),
                                           rtol=1e-5, atol=1e-5)
                self.assertTrue(np.all(np.isnan(points[~hit])))


class BundleTests(unittest.TestCase):
    def test_matching_profiles(self):
        radar = {k: v for k, v in PROFILE.items() if k not in ('name', 'details')}
        self.assertEqual(profile_mismatches(PROFILE, radar), [])
        radar['adc_samples'] = 256.0                           # same number, other type
        self.assertEqual(profile_mismatches(PROFILE, radar), [])

    def test_changed_or_missing_settings_are_named(self):
        radar = dict(PROFILE, freq_slope=70.006, device='AWR1642')
        del radar['frame_period']
        found = profile_mismatches(PROFILE, radar)
        self.assertEqual(len(found), 3)
        for key in ('freq_slope', 'device', 'frame_period'):
            self.assertTrue(any(line.startswith(key + ':') for line in found), key)

    def test_bundle_path_requires_the_node_files(self):
        with self.assertRaises(ValueError):
            bundle_path('')
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaisesRegex(FileNotFoundError, 'model.onnx'):
                bundle_path(tmp)
            for name in ('model.onnx', 'model.json', 'radar_profile.json', 'mmwave_depth.py'):
                open(os.path.join(tmp, name), 'w').close()
            self.assertEqual(bundle_path(tmp + '/.'), os.path.abspath(tmp))

    def test_load_module_by_path(self):
        with tempfile.TemporaryDirectory() as tmp:
            with open(os.path.join(tmp, 'bundle_probe_module.py'), 'w') as f:
                f.write('VALUE = 42\n')
            self.assertEqual(load_module(tmp, 'bundle_probe_module').VALUE, 42)


if __name__ == '__main__':
    unittest.main()
