"""Detection on the range-azimuth map: Spectra -> radar points in the radar frame. NumPy only.

The map is power summed over Doppler, so static objects (most of what a ground robot needs to
avoid) are detected as well as moving ones. Per frame, a cell is a detection when all of:

1. Above the noise floor: at least `floor_db` above the floor of its angle column, taken as
   the `floor_percentile` percentile of that column over the ranges in use. Indoors almost
   every range bin holds some return, so this, not CFAR alone, is what decides "something is
   there". Raw thermal noise fluctuates by under 1 dB here (16 Doppler bins are summed).
2. Above its neighbours in range: at least `cfar_db` above an OS-CFAR level, the `rank`
   order statistic of `train` cells on each side in range beyond `guard` cells. This drops
   the flat skirts of extended clutter. An order statistic, unlike a mean, is not pulled up
   by one neighbouring strong return.
3. A local maximum of the map (3 x 3 neighbourhood): one object smeared over ~20 degrees by
   the 8-antenna array gives one point, not a row of them.
4. Angle sidelobe gate: not more than `sidelobe_db` below the strongest cell at its range
   (over all angles, including outside the field of view).
   Strong returns leak into every angle at their range (the arcs in the heatmap); the cost is
   that a weak object at the same range as a much stronger one is hidden.
5. In the field of view (|angle| <= fov_deg) and at range >= min_range.

Range and sin(angle) are refined by a parabola through the peak and its two neighbours (in
dB), then converted to x forward, y left (radar_link). z is 0: no elevation estimate yet.

Defaults were set on a 50-frame indoor capture (2026-11-11): about 18 points per frame, 99 %
reappearing within 10 cm in the next frame. They must be retuned after channel calibration,
which lowers the sidelobes.

Point fields (all float32): x, y, z (m); velocity (m/s, radial: the strongest Doppler bin of
the cell; sign not yet checked on hardware); snr (dB above the noise floor of rule 1); noise
(that floor, dB in the map's arbitrary units). The names match the earlier on-chip point
cloud driver.
"""
import math

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view

POINT_DTYPE = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                        ('velocity', '<f4'), ('snr', '<f4'), ('noise', '<f4')])


def os_cfar_noise(power_db, guard, train, rank=0.75, axis=0):
    """Order-statistic noise level of every cell along `axis`, from `train` cells on each side
    beyond `guard` cells. Edges are mirrored, so every cell has 2 * train training cells."""
    x = np.moveaxis(np.asarray(power_db), axis, 0)
    half = guard + train
    if x.shape[0] <= half:
        raise ValueError(f'axis of length {x.shape[0]} is too short for guard + train = {half}')
    padded = np.pad(x, [(half, half)] + [(0, 0)] * (x.ndim - 1), mode='reflect')
    win = sliding_window_view(padded, 2 * half + 1, axis=0)         # (n, ..., window)
    cells = np.concatenate([win[..., :train], win[..., -train:]], axis=-1)
    k = min(2 * train - 1, max(0, int(round(rank * 2 * train)) - 1))
    noise = np.partition(cells, k, axis=-1)[..., k]
    return np.moveaxis(noise, 0, axis)


def _local_max(m):
    """Cells >= all 8 neighbours (and strictly > the ones before them, so a flat top gives one)."""
    p = np.pad(m, 1, constant_values=-np.inf)
    c = p[1:-1, 1:-1]
    out = np.ones(m.shape, bool)
    for dr in (-1, 0, 1):
        for da in (-1, 0, 1):
            if dr == da == 0:
                continue
            n = p[1 + dr:p.shape[0] - 1 + dr, 1 + da:p.shape[1] - 1 + da]
            out &= (c > n) if (dr, da) < (0, 0) else (c >= n)
    return out


def _parabola(left, mid, right):
    """Sub-bin offset (-0.5..0.5) of the peak of a parabola through three equally spaced values."""
    den = left - 2 * mid + right
    with np.errstate(divide='ignore', invalid='ignore'):
        d = np.where(den < 0, 0.5 * (left - right) / den, 0.0)
    return np.clip(np.nan_to_num(d), -0.5, 0.5)


class CfarDetector:
    """Range-azimuth detector for one RadarProcessor's spectra (rules in the module docstring)."""

    def __init__(self, processor, floor_db=20.0, cfar_db=3.0, guard=2, train=8, rank=0.75,
                 sidelobe_db=25.0, floor_percentile=25.0, min_range=0.25, fov_deg=60.0,
                 max_points=256):
        if guard < 0 or train < 1:
            raise ValueError('need guard >= 0 and train >= 1')
        if not 0.0 < rank <= 1.0 or not 0.0 <= floor_percentile <= 100.0:
            raise ValueError('rank must be in (0, 1] and floor_percentile in [0, 100]')
        self.processor = processor
        self.floor_db, self.cfar_db, self.sidelobe_db = float(floor_db), float(cfar_db), float(sidelobe_db)
        self.guard, self.train, self.rank = int(guard), int(train), float(rank)
        self.floor_percentile = float(floor_percentile)
        self.min_range, self.fov_deg, self.max_points = float(min_range), float(fov_deg), int(max_points)
        s_max = math.sin(math.radians(fov_deg))
        ranges, sins = processor.ranges, processor.sin_angles
        self.valid = (ranges[:, None] >= min_range) & (np.abs(sins)[None, :] <= s_max + 1e-9)
        self._rows = ranges >= min_range
        if not self.valid.any():
            raise ValueError('min_range and fov_deg leave no cells to search')
        self._sin_step = sins[1] - sins[0]          # uniform in sin(angle); negative if angle_sign = -1

    def params(self):
        return dict(floor_db=self.floor_db, cfar_db=self.cfar_db, guard=self.guard, train=self.train,
                    rank=self.rank, sidelobe_db=self.sidelobe_db, floor_percentile=self.floor_percentile,
                    min_range=self.min_range, fov_deg=self.fov_deg, max_points=self.max_points)

    def detect(self, spectra):
        """Return a POINT_DTYPE array of detections, strongest first."""
        p = self.processor
        ra = np.asarray(spectra.range_azimuth_db, np.float64)
        floor = np.percentile(ra[self._rows], self.floor_percentile, axis=0)[None, :]
        local = os_cfar_noise(ra, self.guard, self.train, self.rank, axis=0)
        # Peaks and the sidelobe reference use every angle, so a return just outside the field
        # of view does not leave a false peak at its edge.
        row_peak = ra.max(axis=1, keepdims=True)
        hit = (self.valid & (ra - floor >= self.floor_db) & (ra - local >= self.cfar_db)
               & _local_max(ra) & (ra >= row_peak - self.sidelobe_db))
        ri, ai = np.nonzero(hit)
        snr = (ra - floor)[ri, ai]
        if len(ri) > self.max_points:
            keep = np.argsort(snr)[::-1][:self.max_points]
            ri, ai, snr = ri[keep], ai[keep], snr[keep]

        n_r, n_a = ra.shape
        inner_r = (ri > 0) & (ri < n_r - 1)
        inner_a = (ai > 0) & (ai < n_a - 1)
        dr = np.where(inner_r, _parabola(ra[np.maximum(ri - 1, 0), ai], ra[ri, ai],
                                         ra[np.minimum(ri + 1, n_r - 1), ai]), 0.0)
        da = np.where(inner_a, _parabola(ra[ri, np.maximum(ai - 1, 0)], ra[ri, ai],
                                         ra[ri, np.minimum(ai + 1, n_a - 1)]), 0.0)
        rng = (ri + dr) * p.range_bin
        s = np.clip(p.sin_angles[ai] + da * self._sin_step, -1.0, 1.0)

        out = np.zeros(len(ri), POINT_DTYPE)
        out['x'] = rng * np.sqrt(1.0 - s * s)
        out['y'] = rng * s                          # +sin(angle) = left, given angle_sign
        out['velocity'] = p.velocities[spectra.doppler_index[ri, ai]]
        out['snr'] = snr
        out['noise'] = floor[0, ai]
        return out[np.argsort(out['snr'])[::-1]]
