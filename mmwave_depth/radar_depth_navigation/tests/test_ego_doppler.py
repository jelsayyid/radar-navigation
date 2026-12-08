"""Ego-motion Doppler compensation: synthetic moving radar, and equality with the bundle at rest."""
import glob
import json
import os
import unittest

import numpy as np

from radar_depth_navigation.bundle import load_module
from radar_depth_navigation.ego_doppler import ChirpTiming, compensate, near_doppler_notch, range_bin_m, speed_at

BUNDLES = sorted(glob.glob(os.path.expanduser('~/mmwave_depth/radar0_*')))
PROFILE = json.load(open(os.path.join(BUNDLES[0], 'radar_profile.json'))) if BUNDLES else None


def moving_target(timing, speed, r0=0.40, cos_theta=1.0, samples=256, fs=5e6, slope=67.75e12):
    """Complex I/Q (loops, tx, rx, samples) of one static point while the radar moves forward."""
    c = 299792458.0
    t = timing.times[:, :, None, None]                          # chirp start times
    r = r0 - speed * cos_theta * t                              # range at each chirp
    n = np.arange(samples)[None, None, None, :]
    beat = 2 * slope * r / c                                    # beat frequency, positive range bins
    phase = 2 * np.pi * beat * n / fs + 4 * np.pi * r / timing.wavelength
    return np.broadcast_to(np.exp(1j * phase), t.shape[:2] + (4, samples)).astype(np.complex64)


def doppler_profile(iq):
    """Energy per Doppler bin (fftshifted: zero in the middle) at the strongest range bin."""
    rd = np.fft.fftshift(np.fft.fft(np.fft.fft(iq, axis=3), axis=0), axes=0)
    power = (np.abs(rd) ** 2).sum(axis=(1, 2))                  # (doppler, range)
    return power[:, np.argmax(power.sum(axis=0))]


@unittest.skipIf(PROFILE is None, 'no model bundle in ~/mmwave_depth')
class EgoDopplerTests(unittest.TestCase):
    def setUp(self):
        self.timing = ChirpTiming.from_profile(PROFILE)

    def test_timing_matches_the_profile(self):
        self.assertAlmostEqual(self.timing.chirp_s, 125e-6)
        self.assertAlmostEqual(self.timing.loop_s, 375e-6)
        self.assertAlmostEqual(self.timing.wavelength, 3.789e-3, places=5)
        self.assertAlmostEqual(self.timing.bins(0.05), 0.05 / 0.0789387, places=4)
        self.assertEqual(self.timing.times.shape, (64, 3))

    def test_static_target_returns_to_zero_doppler(self):
        zero = 32                                               # fftshifted zero-Doppler bin
        at_rest = doppler_profile(moving_target(self.timing, 0.0))
        self.assertGreater(at_rest[zero] / at_rest.sum(), 0.999)
        moving = moving_target(self.timing, 0.05)
        raw = doppler_profile(moving)
        self.assertLess(raw[zero] / raw.sum(), 0.4)             # 0.63 bin off: smeared
        far = np.r_[0:zero - 3, zero + 4:64]
        self.assertGreater(raw[far].sum() / raw.sum(), 0.02)    # leaks into far bins too
        fixed = doppler_profile(compensate(moving, 0.05, self.timing))
        self.assertGreater(fixed[zero] / fixed.sum(), 0.999)    # back to a clean zero bin
        wrong = doppler_profile(compensate(moving, 0.05, self.timing, sign=-1))
        self.assertLess(wrong[zero] / wrong.sum(), raw[zero] / raw.sum())

    def test_off_boresight_residual_is_small(self):
        # floor 0.30 m away from 0.19 m up: 39 deg below the boresight
        cos_theta = np.sqrt(1 - (0.19 / 0.30) ** 2)
        fixed = doppler_profile(compensate(moving_target(self.timing, 0.05, cos_theta=cos_theta), 0.05, self.timing))
        raw = doppler_profile(moving_target(self.timing, 0.05, cos_theta=cos_theta))
        self.assertGreater(fixed[32] / fixed.sum(), 0.9)
        self.assertGreater(fixed[32] / fixed.sum(), raw[32] / raw.sum())

    def test_zero_speed_gives_the_bundles_exact_model_input(self):
        runner = load_module(BUNDLES[0], 'mmwave_depth')
        rng = np.random.default_rng(0)
        raw = rng.integers(-2000, 2000, size=(64, 3, 4, 512), dtype=np.int16)
        expected = runner.radar_spectrum(raw)
        got = runner.radar_spectrum(compensate(runner.iq_from_iiqq(raw), 0.0, self.timing))
        np.testing.assert_array_equal(got, expected)

    def test_range_bin_and_notch(self):
        self.assertAlmostEqual(range_bin_m(PROFILE), 0.0432, places=4)
        near = moving_target(self.timing, 0.05, r0=0.40)                # range bin ~9
        far = moving_target(self.timing, 0.05, r0=1.50)                 # range bin ~35
        both = near + far
        np.testing.assert_allclose(near_doppler_notch(both, 21, 1.0), both, atol=1e-3)

        def per_range_doppler(q):
            rd = np.fft.fft(np.fft.fft(q, axis=3), axis=0)
            return (np.abs(rd) ** 2).sum(axis=(1, 2))                  # (doppler, range), unshifted
        before, after = per_range_doppler(both), per_range_doppler(near_doppler_notch(both, 21, 0.1))
        np.testing.assert_allclose(after[0], before[0], rtol=1e-4)      # zero Doppler: untouched
        np.testing.assert_allclose(after[:, 21:], before[:, 21:], rtol=1e-3, atol=1e-2)   # beyond the cut
        moving_near = before[1:, :21].sum()
        self.assertGreater(moving_near, 0.5 * before[:, :21].sum())     # the smear is there
        self.assertAlmostEqual(after[1:, :21].sum() / moving_near, 0.01, places=3)       # x0.1 amplitude

    def test_shape_check_and_speed_lookup(self):
        with self.assertRaises(ValueError):
            compensate(np.zeros((32, 3, 4, 8), np.complex64), 0.05, self.timing)
        history = [(10.0, 0.0), (10.05, 0.03), (10.10, 0.05)]
        self.assertEqual(speed_at(history, 10.09), 0.05)
        self.assertEqual(speed_at(history, 10.04), 0.03)
        self.assertIsNone(speed_at(history, 11.0))
        self.assertIsNone(speed_at([], 10.0))


if __name__ == '__main__':
    unittest.main()
