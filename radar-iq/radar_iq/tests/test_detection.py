"""Offline checks of range-azimuth detection on synthetic I/Q (same target model as test_dsp)."""
import math
import unittest

import numpy as np

from radar_iq.capture import DEFAULT_CFG, RadarConfig
from radar_iq.dsp import POINT_DTYPE, CfarDetector, RadarProcessor
from radar_iq.dsp.detection import os_cfar_noise
from test_dsp import target


def scene(cfg, targets, noise=5.0):
    """Sum of point targets: (range, sin_angle, velocity, amplitude) each."""
    iq = np.zeros((cfg.n_chirps, cfg.n_rx, cfg.n_samples), np.complex128)
    for r, s, v, a in targets:
        iq += target(cfg, r, s, v, amplitude=a, noise=0.0)
    rand = np.random.default_rng(7)
    iq = iq + noise * (rand.standard_normal(iq.shape) + 1j * rand.standard_normal(iq.shape))
    return iq.astype(np.complex64)


class DetectionTests(unittest.TestCase):
    def setUp(self):
        self.cfg = RadarConfig(str(DEFAULT_CFG))
        self.proc = RadarProcessor(self.cfg)
        self.det = CfarDetector(self.proc)

    def detect(self, targets, det=None, proc=None):
        proc = proc or self.proc
        return (det or self.det).detect(proc.process(scene(self.cfg, targets)))

    def assert_point_at(self, pts, rng, sin_angle, tol=0.06):
        x, y = rng * math.sqrt(1 - sin_angle ** 2), rng * sin_angle
        d = np.hypot(pts['x'] - x, pts['y'] - y)
        self.assertTrue(len(pts) and d.min() < tol,
                        f'no point within {tol} m of ({x:.2f}, {y:.2f}); got {pts[["x", "y"]]}')
        return pts[np.argmin(d)]

    def test_single_target_gives_one_accurate_point(self):
        for rng, s in ((3.0, 0.5), (1.2, -0.25), (6.5, 0.0), (2.2, 0.31)):
            pts = self.detect([(rng, s, 0.0, 2000.0)])
            self.assertEqual(pts.dtype, POINT_DTYPE)
            self.assertEqual(len(pts), 1, f'target at {rng} m, sin {s}: {pts}')
            p = self.assert_point_at(pts, rng, s, tol=0.05)     # sub-bin interpolation
            self.assertEqual(p['z'], 0.0)
            self.assertGreater(p['snr'], 40.0)

    def test_noise_only_gives_no_points(self):
        self.assertEqual(len(self.detect([])), 0)

    def test_targets_at_same_range_different_angles(self):
        pts = self.detect([(3.0, -0.45, 0.0, 2000.0), (3.0, 0.4, 0.0, 1500.0)])
        self.assert_point_at(pts, 3.0, -0.45)
        self.assert_point_at(pts, 3.0, 0.4)

    def test_weak_target_at_other_range_is_kept(self):
        pts = self.detect([(2.0, 0.0, 0.0, 2000.0), (4.0, 0.3, 0.0, 60.0)])   # 30 dB weaker
        self.assert_point_at(pts, 2.0, 0.0)
        self.assert_point_at(pts, 4.0, 0.3)

    def test_sidelobe_gate(self):
        strong = (3.0, -0.6, 0.0, 2000.0)
        weak = lambda db: (3.0, 0.6, 0.0, 2000.0 / 10 ** (db / 20))
        pts = self.detect([strong, weak(20)])                    # 20 dB weaker: kept
        self.assertEqual(len(pts), 2)
        self.assert_point_at(pts, 3.0, 0.6, tol=0.1)
        self.assertEqual(len(self.detect([strong, weak(30)])), 1)   # 30 dB weaker: hidden
        # Without the gate the weak target returns, but so do sidelobes of the strong one.
        loose = self.detect([strong, weak(30)], CfarDetector(self.proc, sidelobe_db=40.0))
        self.assert_point_at(loose, 3.0, 0.6, tol=0.3)    # pulled ~0.2 m by the sidelobes
        self.assertGreater(len(loose), 2)

    def test_moving_target_velocity(self):
        p = self.assert_point_at(self.detect([(2.5, 0.2, 0.4, 2000.0)]), 2.5, 0.2)
        self.assertLessEqual(abs(p['velocity'] - 0.4), self.proc.velocity_bin)

    def test_field_of_view_and_min_range(self):
        self.assertEqual(len(self.detect([(0.15, 0.0, 0.0, 2000.0)])), 0)        # under min_range
        self.assertEqual(len(self.detect([(3.0, 0.95, 0.0, 2000.0)])), 0)        # 72 deg > 60,
        # including no false peak at the 60 deg edge from its main lobe
        wide = CfarDetector(self.proc, fov_deg=80.0)
        self.assert_point_at(self.detect([(3.0, 0.95, 0.0, 2000.0)], wide), 3.0, 0.95, tol=0.1)

    def test_angle_sign_mirrors_y(self):
        flipped = RadarProcessor(self.cfg, angle_sign=-1)
        pts = self.detect([(3.0, 0.5, 0.0, 2000.0)], CfarDetector(flipped), flipped)
        self.assert_point_at(pts, 3.0, -0.5)

    def test_max_points_keeps_strongest(self):
        targets = [(1.0 + 0.5 * k, 0.0, 0.0, 200.0 * (k + 1)) for k in range(5)]
        pts = self.detect(targets, CfarDetector(self.proc, max_points=2))
        self.assertEqual(len(pts), 2)
        self.assertGreater(pts['snr'][0], pts['snr'][1])
        self.assert_point_at(pts, 3.0, 0.0)                                       # the strongest

    def test_os_cfar_ignores_one_strong_neighbour(self):
        col = np.zeros((40, 1))
        col[20] = 50.0
        noise = os_cfar_noise(col, guard=1, train=4, rank=0.75)
        self.assertEqual(noise[24, 0], 0.0)          # 20 is in its training window
        self.assertEqual(noise[20, 0], 0.0)


if __name__ == '__main__':
    unittest.main()
