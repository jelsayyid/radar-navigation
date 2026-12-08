"""Raw AWR1843BOOST frames from the DCA1000 -> range, Doppler and azimuth spectra. NumPy only.

Frame layout (mmWave SDK demo, TDM-MIMO): n_loops loops of 3 chirps, each chirp sent from
one TX antenna and received on 4 RX antennas, n_samples complex samples per chirp.

With the standard xWR18xx antenna layout, TX0 and TX2 (chirpCfg TX masks 1 and 4) form an
8-element horizontal virtual array at half-wavelength spacing: TX0 gives elements 0-3 and
TX2, two wavelengths further along, gives elements 4-7. TX1 (mask 2) is the vertically offset
row, kept for a later elevation estimate.

Not yet checked on hardware (see docs/DCA1000_STREAMING.md): which side is +azimuth
(angle_sign), the physical sign of Doppler, and per-channel phase calibration.
"""
import math
from dataclasses import dataclass

import numpy as np

SPEED_OF_LIGHT = 299792458.0
AZIMUTH_TX_MASKS = (1, 4)    # TX0, TX2: the 8-element horizontal virtual array, in order
ELEVATION_TX_MASK = 2        # TX1


def taper(n):
    """Hann taper without its zero end points, so no sample or antenna is thrown away."""
    return np.hanning(n + 2)[1:-1]


def to_db(power):
    return 10.0 * np.log10(power + 1e-12)


def iq_pairs(raw, q_first=True):
    """DCA1000 frame bytes -> int16 array of shape (samples, 2) holding [I, Q] per sample.

    Same word order handling as dca1000.to_iq, but kept as int16 for publishing raw data.
    """
    w = np.frombuffer(raw, dtype='<i2').reshape(-1, 4)
    first, second = w[:, 0:2].reshape(-1), w[:, 2:4].reshape(-1)
    i, q = (second, first) if q_first else (first, second)
    pairs = np.empty((i.size, 2), np.int16)
    pairs[:, 0], pairs[:, 1] = i, q
    return pairs


@dataclass
class Spectra:
    range_azimuth_db: np.ndarray    # (range, angle): power summed over Doppler bins, dB
    range_doppler_db: np.ndarray    # (range, doppler): power summed over all 12 channels, dB
    doppler_index: np.ndarray       # (range, angle): strongest Doppler bin of each cell


class RadarProcessor:
    """Range FFT -> Doppler FFT -> TDM phase correction -> azimuth FFT, for one frame."""

    def __init__(self, cfg, angle_bins=64, max_range=8.0, angle_sign=1, calibration=None):
        masks = list(cfg.chirp_tx_masks)
        if cfg.n_rx != 4 or sorted(masks) != [1, 2, 4]:
            raise ValueError('expected 4 RX and loops of 3 chirps using TX0, TX1 and TX2 once each '
                             f'(got {cfg.n_rx} RX, chirp TX masks {masks})')
        if angle_bins < 8 or angle_bins % 2:
            raise ValueError('angle_bins must be an even number of at least 8')
        if angle_sign not in (1, -1):
            raise ValueError('angle_sign must be 1 or -1')
        self.n_loops, self.n_rx, self.n_samples = cfg.n_loops, cfg.n_rx, cfg.n_samples
        self.chirps_per_loop = cfg.chirps_per_loop
        self.azimuth_chirps = [masks.index(m) for m in AZIMUTH_TX_MASKS]
        self.elevation_chirp = masks.index(ELEVATION_TX_MASK)

        # Geometry of the axes.
        chirp_s = (cfg.idle_us + cfg.ramp_end_us) * 1e-6
        self.loop_s = chirp_s * self.chirps_per_loop
        adc_mid_s = cfg.adc_start_us * 1e-6 + 0.5 * cfg.n_samples / (cfg.sample_rate_ksps * 1e3)
        self.wavelength = SPEED_OF_LIGHT / (cfg.start_ghz * 1e9 + cfg.slope_mhz_us * 1e12 * adc_mid_s)
        self.range_bin = cfg.range_bin_m
        self.n_range = min(cfg.n_samples, int(max_range / self.range_bin) + 1)
        self.ranges = np.arange(self.n_range) * self.range_bin
        doppler = np.arange(self.n_loops) - self.n_loops // 2          # bin numbers after fftshift
        self.velocity_bin = self.wavelength / (2 * self.n_loops * self.loop_s)
        self.velocities = doppler * self.velocity_bin
        self.angle_bins, self.angle_sign = angle_bins, angle_sign
        # Half-wavelength spacing: azimuth FFT bin m sits at sin(angle) = 2 m / angle_bins.
        self.sin_angles = angle_sign * 2.0 * (np.arange(angle_bins) - angle_bins // 2) / angle_bins

        self._w_range = taper(self.n_samples)
        self._w_doppler = taper(self.n_loops)[:, None, None, None]
        self._w_angle = taper(len(AZIMUTH_TX_MASKS) * self.n_rx)[None, :, None]
        # Chirp k of a loop is sent k/chirps_per_loop of a loop after chirp 0, so a moving target
        # adds a Doppler-dependent phase to that TX's antennas; undo it per Doppler bin.
        offsets = np.arange(self.chirps_per_loop) / self.chirps_per_loop
        self._tdm = np.exp(-2j * np.pi * doppler[:, None] * offsets[None, :] / self.n_loops)
        self._tdm = self._tdm[:, :, None, None]
        if calibration is None:
            calibration = np.ones((self.chirps_per_loop, self.n_rx), np.complex128)
        self.calibration = np.asarray(calibration, np.complex128).reshape(self.chirps_per_loop, self.n_rx)

    def process(self, iq):
        """iq: complex samples of one frame, any shape holding (chirp, rx, sample) in that order."""
        x = np.asarray(iq).reshape(self.n_loops, self.chirps_per_loop, self.n_rx, self.n_samples)
        x = x - x.mean(axis=-1, keepdims=True)                               # ADC DC offset
        r = np.fft.fft(x * self._w_range, axis=-1)[..., :self.n_range]       # (loop, tx, rx, range)
        d = np.fft.fftshift(np.fft.fft(r * self._w_doppler, axis=0), axes=0)  # (doppler, tx, rx, range)
        d = d * self._tdm * self.calibration[None, :, :, None]
        range_doppler = (d.real ** 2 + d.imag ** 2).sum(axis=(1, 2))          # (doppler, range)
        horizontal = np.concatenate([d[:, c] for c in self.azimuth_chirps], axis=1)  # (doppler, 8, range)
        a = np.fft.fftshift(np.fft.fft(horizontal * self._w_angle, n=self.angle_bins, axis=1), axes=1)
        power = a.real ** 2 + a.imag ** 2                                     # (doppler, angle, range)
        return Spectra(range_azimuth_db=to_db(power.sum(axis=0).T),
                       range_doppler_db=to_db(range_doppler.T),
                       doppler_index=power.argmax(axis=0).T)


class BevProjector:
    """Nearest-bin lookup from a (range, angle) map onto a Cartesian grid in the radar frame.

    Grid rows run along y (right to left), columns along x (forward), as in nav_msgs/OccupancyGrid
    with origin `origin` in the radar frame. Cells outside the field of view are invalid.
    """

    def __init__(self, processor, resolution=0.05, min_range=0.25, fov_deg=60.0):
        max_range = float(processor.ranges[-1])
        s_max = math.sin(math.radians(fov_deg))
        self.resolution = resolution
        self.nx = math.ceil(max_range / resolution)
        self.ny = 2 * math.ceil(max_range * s_max / resolution)
        self.origin = (0.0, -self.ny / 2 * resolution)
        xs = (np.arange(self.nx) + 0.5) * resolution
        ys = self.origin[1] + (np.arange(self.ny) + 0.5) * resolution
        x, y = np.meshgrid(xs, ys)
        r = np.hypot(x, y)
        s = y / r
        ri = np.rint(r / processor.range_bin).astype(int)
        n = processor.angle_bins
        ai = np.rint(processor.angle_sign * s * n / 2).astype(int) + n // 2
        self.valid = ((r >= min_range) & (r <= max_range) & (np.abs(s) <= s_max)
                      & (ri < processor.n_range) & (ai >= 0) & (ai < n))
        self._ri, self._ai = ri[self.valid], ai[self.valid]

    def project(self, range_azimuth, fill=np.nan):
        out = np.full(self.valid.shape, fill, dtype=np.float32)
        out[self.valid] = range_azimuth[self._ri, self._ai]
        return out


def display_level(values_db, valid, dynamic_range_db=35.0):
    """Scale dB values to 0..1 for display: the median of the valid cells (roughly the noise
    floor) maps to 0 and `dynamic_range_db` above it maps to 1. Invalid cells become 0."""
    floor = float(np.median(values_db[valid])) if valid.any() else 0.0
    level = np.clip((values_db - floor) / dynamic_range_db, 0.0, 1.0)
    return np.where(valid, level, 0.0)
