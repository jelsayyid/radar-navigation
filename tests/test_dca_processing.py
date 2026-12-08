"""Offline checks of DCA1000 raw-frame handling and range/Doppler/azimuth processing.

Synthetic targets follow the model the processing assumes (half-wavelength 8-element horizontal
array from TX0 then TX2, TDM chirps). They check internal consistency only; the physical sign
of azimuth and Doppler must still be checked with a reflector on the real radar.
"""
import math
import unittest
from pathlib import Path

import numpy as np

from radar_navigation.dca.dca1000 import RadarConfig, to_iq
from radar_navigation.dca.processing import (SPEED_OF_LIGHT, BevProjector, RadarProcessor,
                                             display_level, iq_pairs)

CONFIG = Path(__file__).resolve().parents[1] / 'config'
AZIMUTH_POSITION = {1: 0, 4: 4, 2: 2}     # TX mask -> first virtual element (half-wavelengths)


def target(cfg, rng, sin_angle, velocity, amplitude=2000.0, channel_phase=None, noise=5.0):
    """IQ of one frame, (chirp, rx, sample), for a point target at 0 elevation."""
    proc = RadarProcessor(cfg)
    n = np.arange(cfg.n_samples)
    beat = 2 * cfg.slope_mhz_us * 1e12 * rng / SPEED_OF_LIGHT
    fast = np.exp(2j * np.pi * beat * n / (cfg.sample_rate_ksps * 1e3))
    chirp_s = (cfg.idle_us + cfg.ramp_end_us) * 1e-6
    doppler_hz = 2 * velocity / proc.wavelength
    iq = np.empty((cfg.n_chirps, cfg.n_rx, cfg.n_samples), np.complex128)
    for c in range(cfg.n_chirps):
        mask = cfg.chirp_tx_masks[c % cfg.chirps_per_loop]
        for rx in range(cfg.n_rx):
            position = AZIMUTH_POSITION[mask] + rx
            phase = math.pi * position * sin_angle + 2 * math.pi * doppler_hz * c * chirp_s
            if channel_phase is not None:
                phase += channel_phase[c % cfg.chirps_per_loop, rx]
            iq[c, rx] = amplitude * np.exp(1j * phase) * fast
    rand = np.random.default_rng(0)
    iq += noise * (rand.standard_normal(iq.shape) + 1j * rand.standard_normal(iq.shape))
    return iq.astype(np.complex64)


class DcaProcessingTests(unittest.TestCase):
    def setUp(self):
        self.cfg = RadarConfig(str(CONFIG / 'awr1843_raw.cfg'))

    def peak(self, spectra):
        return np.unravel_index(np.argmax(spectra.range_azimuth_db), spectra.range_azimuth_db.shape)

    def test_packaged_config(self):
        cfg = self.cfg
        self.assertTrue(cfg.raw_lvds)
        self.assertEqual((cfg.n_loops, cfg.chirps_per_loop, cfg.n_rx, cfg.n_samples), (16, 3, 4, 256))
        self.assertEqual(cfg.chirp_tx_masks, [1, 4, 2])
        self.assertEqual(cfg.frame_bytes, 196608)
        self.assertAlmostEqual(cfg.range_bin_m, 0.0436, places=4)
        proc = RadarProcessor(cfg)
        self.assertAlmostEqual(proc.velocity_bin * 8, 0.65, places=2)   # aliasing limit

    def test_raw_config_matches_point_cloud_profile(self):
        strip = lambda p: [l.strip() for l in p.read_text().splitlines()
                           if l.strip() and not l.startswith('%')]
        raw, cloud = strip(CONFIG / 'awr1843_raw.cfg'), strip(CONFIG / 'awr1843_profile.cfg')
        differ = [(a, b) for a, b in zip(raw, cloud) if a != b]
        self.assertEqual(len(raw), len(cloud))
        self.assertEqual(differ, [('lvdsStreamCfg -1 0 1 0', 'lvdsStreamCfg -1 0 0 0')])

    def test_iq_pairs_match_to_iq(self):
        # 3 chirps x 4 RX x 8 samples, two int16 words (I and Q) per complex sample
        raw = np.random.default_rng(1).integers(-32768, 32767, 2 * 3 * 4 * 8, dtype=np.int16).tobytes()
        for q_first in (True, False):
            pairs = iq_pairs(raw, q_first)
            expected = to_iq(raw, 3, 4, 8, q_first).reshape(-1)
            np.testing.assert_array_equal(pairs[:, 0] + 1j * pairs[:, 1], expected)

    def test_static_target_range_and_angle(self):
        proc = RadarProcessor(self.cfg)
        for rng, sin_angle in ((3.0, 0.5), (1.2, -0.25), (6.5, 0.0)):
            r, a = self.peak(proc.process(target(self.cfg, rng, sin_angle, 0.0)))
            self.assertLessEqual(abs(proc.ranges[r] - rng), proc.range_bin)
            self.assertLessEqual(abs(proc.sin_angles[a] - sin_angle), 2 / proc.angle_bins)

    def test_moving_target_doppler_and_tdm_correction(self):
        proc = RadarProcessor(self.cfg)
        for velocity in (0.4, -0.3):
            spectra = proc.process(target(self.cfg, 2.0, -0.5, velocity))
            r, a = self.peak(spectra)
            self.assertLessEqual(abs(proc.sin_angles[a] + 0.5), 2 / proc.angle_bins)
            doppler = proc.velocities[spectra.doppler_index[r, a]]
            self.assertLessEqual(abs(doppler - velocity), proc.velocity_bin)

    def test_angle_sign_mirrors_angles(self):
        flipped = RadarProcessor(self.cfg, angle_sign=-1)
        _, a = self.peak(flipped.process(target(self.cfg, 3.0, 0.5, 0.0)))
        self.assertLessEqual(abs(flipped.sin_angles[a] + 0.5), 2 / flipped.angle_bins)

    def test_calibration_removes_channel_phase_errors(self):
        errors = np.random.default_rng(2).uniform(-math.pi, math.pi, (3, 4))
        iq = target(self.cfg, 3.0, 0.3, 0.0, channel_phase=errors)
        proc = RadarProcessor(self.cfg, calibration=np.exp(-1j * errors))
        _, a = self.peak(proc.process(iq))
        self.assertLessEqual(abs(proc.sin_angles[a] - 0.3), 2 / proc.angle_bins)

    def test_bird_eye_view_places_target(self):
        proc = RadarProcessor(self.cfg)
        bev = BevProjector(proc)
        rng, sin_angle = 3.0, 0.5
        grid = bev.project(proc.process(target(self.cfg, rng, sin_angle, 0.0)).range_azimuth_db,
                           fill=-np.inf)
        row, col = np.unravel_index(np.argmax(grid), grid.shape)
        x = bev.origin[0] + (col + .5) * bev.resolution
        y = bev.origin[1] + (row + .5) * bev.resolution
        expected = (rng * math.sqrt(1 - sin_angle ** 2), rng * sin_angle)   # +sin = +y = left
        self.assertLess(math.hypot(x - expected[0], y - expected[1]), 0.15)
        level = display_level(grid, bev.valid)
        self.assertEqual(level[~bev.valid].max(), 0.0)
        self.assertAlmostEqual(level[row, col], 1.0)

    def test_rejects_other_antenna_patterns(self):
        cfg = RadarConfig(str(CONFIG / 'awr1843_raw.cfg'))
        cfg.chirp_tx_masks = [1, 4, 4]
        with self.assertRaises(ValueError):
            RadarProcessor(cfg)


if __name__ == '__main__':
    unittest.main()
