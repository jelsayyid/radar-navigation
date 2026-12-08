"""Classical point cloud (radar_depth_navigation.classical): a synthetic target, and noise alone."""
import math
import unittest

import numpy as np

from radar_depth_navigation.classical import RANGE_BIN, points


def frame(targets, noise=1.0, seed=0, loops=64):
    """Complex I/Q (loops, 3 TX, 4 RX, 256) of point targets (range m, sin azimuth, amplitude), static."""
    rng = np.random.default_rng(seed)
    iq = (rng.normal(size=(loops, 3, 4, 256)) + 1j * rng.normal(size=(loops, 3, 4, 256))) * noise
    n = np.arange(256)
    for r, sin_az, amp in targets:
        beat = np.exp(1j * 2 * np.pi * (r / RANGE_BIN) * n / 256)       # lands on range bin r / 0.0432
        # virtual array: TX0 RX0-3 and TX2 RX0-3 are the 8-element row, half a wavelength apart
        for tx, offset in ((0, 0), (2, 4)):
            for rx in range(4):
                iq[:, tx, rx, :] += amp * beat * np.exp(1j * np.pi * sin_az * (offset + rx))
        for rx in range(4):                                             # TX1: elevated row above 2-5
            iq[:, 1, rx, :] += amp * beat * np.exp(1j * np.pi * sin_az * (2 + rx))
    return iq.astype(np.complex64)


class ClassicalTests(unittest.TestCase):
    def test_a_static_target_lands_at_its_range_and_side(self):
        p = points(frame([(1.5, 0.0, 30.0)]))
        self.assertGreaterEqual(len(p), 1)
        best = p[np.argmax(p[:, 4])]
        self.assertAlmostEqual(math.hypot(*best[:3]), 1.5, delta=RANGE_BIN)
        self.assertAlmostEqual(best[1], 0.0, delta=0.06)                 # straight ahead
        self.assertAlmostEqual(best[3], 0.0, delta=1e-6)                 # zero Doppler
        left = points(frame([(1.5, -0.4, 30.0)]))
        right = points(frame([(1.5, 0.4, 30.0)]))
        y_left = left[np.argmax(left[:, 4])][1]
        y_right = right[np.argmax(right[:, 4])][1]
        self.assertGreater(abs(y_left - y_right), 0.8)                   # the two sides come out apart
        self.assertLess(y_left * y_right, 0)

    def test_noise_alone_gives_almost_nothing(self):
        counts = [len(points(frame([], seed=s))) for s in range(5)]
        self.assertLessEqual(max(counts), 2)                             # 15 dB CFAR: rare false alarms

    def test_sixteen_loops_still_finds_the_target(self):
        p = points(frame([(2.0, 0.2, 30.0)], loops=64), loops=16)
        self.assertAlmostEqual(math.hypot(*p[np.argmax(p[:, 4])][:3]), 2.0, delta=RANGE_BIN)


if __name__ == '__main__':
    unittest.main()
