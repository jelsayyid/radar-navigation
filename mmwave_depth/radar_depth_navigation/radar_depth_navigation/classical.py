"""A classical radar point cloud from one raw frame: the AWR1843 demo firmware's chain, in numpy.

The radar's own point cloud (radar_navigation's awr1843_driver) comes from TI's mmWave SDK demo on
the radar: windowed range FFT, windowed Doppler FFT per virtual antenna, non-coherent integration,
CFAR along range then Doppler (config/awr1843_profile.cfg: range CASO, window 8, guard 4, 15 dB;
Doppler CA, window 4, guard 2, cyclic, 15 dB; peak grouping), Doppler FoV +-1 m/s, range FoV
0-8.92 m, no static clutter removal, then angle estimation over the virtual array. This module runs
the same steps in numpy on the raw frames recorded for the learned-depth model (profile A: 64 loops
x 3 TX x 4 RX x 256 samples), so both can be compared on identical recorded motion. It is not the
firmware's output: the chirp profile differs (the demo uses 16 loops at 10 Hz: about 0.6 m/s Doppler
resolution against 0.079 m/s here); `loops` takes a subset to coarsen the Doppler resolution.

Output: (N, 5) float32 points x, y, z, doppler, snr_db in radar_link (x forward, y left, z up).
Conventions checked on a known scene (run 9 at rest, 2026-11-17): the corner reflector came out on
the right as in the photo with azimuth_sign +1, and at floor height with elevation_sign -1 (the
default here). Its reflection centre is its inner corner, ~0.18 m behind its front edges.
"""
import math

import numpy as np

RANGE_BIN = 0.0432           # m per range FFT bin (profile A)
DOPPLER_RES = 0.0789387      # m/s per Doppler bin with all 64 loops


def _cfar_db(power_db, axis, win, guard, thr_db, mode='ca', cyclic=False):
    """Cells above the local noise average (CA, or CASO: the smaller side) by thr_db, along `axis`."""
    x = np.moveaxis(power_db, axis, -1)
    n = x.shape[-1]
    lin = 10 ** (x / 10)
    if cyclic:
        padded = np.concatenate([lin[..., -(win + guard):], lin, lin[..., :win + guard]], axis=-1)
    else:
        padded = np.concatenate([np.full(lin.shape[:-1] + (win + guard,), np.nan), lin,
                                 np.full(lin.shape[:-1] + (win + guard,), np.nan)], axis=-1)
    idx = np.arange(n) + win + guard
    left = np.stack([padded[..., idx - guard - k] for k in range(1, win + 1)], axis=-1)
    right = np.stack([padded[..., idx + guard + k] for k in range(1, win + 1)], axis=-1)
    import warnings
    with warnings.catch_warnings(), np.errstate(invalid='ignore', all='ignore'):
        warnings.simplefilter('ignore', RuntimeWarning)
        lmean, rmean = np.nanmean(left, axis=-1), np.nanmean(right, axis=-1)
        if mode == 'caso':
            noise = np.where(np.isnan(lmean), rmean, np.where(np.isnan(rmean), lmean, np.minimum(lmean, rmean)))
        else:
            noise = np.nanmean(np.concatenate([left, right], axis=-1), axis=-1)
        hit = x > 10 * np.log10(noise) + thr_db
    return np.moveaxis(hit, -1, axis)


def points(iq, loops=None, azimuth_sign=1.0, elevation_sign=-1.0, max_range=8.92, max_speed=1.0):
    """Classical detections of one frame.

    Args:
        iq: complex (64 loops, 3 TX, 4 RX, 256 samples), e.g. the bundle's iq_from_iiqq(raw frame).
        loops: use only the first `loops` chirp loops (coarser Doppler, like the demo's 16).
        azimuth_sign, elevation_sign: +1/-1 conventions, fixed by comparing with a known scene.
    """
    iq = np.asarray(iq)
    if loops:
        iq = iq[:loops]
    n_loops, _, _, n_samp = iq.shape
    rng = np.fft.fft(iq * np.hanning(n_samp).astype(np.float32), axis=3)          # range FFT, windowed
    rd = np.fft.fftshift(np.fft.fft(rng * np.hanning(n_loops)[:, None, None, None].astype(np.float32), axis=0),
                         axes=0)                                                     # Doppler FFT, windowed
    power = (np.abs(rd) ** 2).sum(axis=(1, 2))                                       # (doppler, range)
    power_db = 10 * np.log10(power + 1e-12)
    dres = DOPPLER_RES * 64 / n_loops
    dop_bins = (np.arange(n_loops) - n_loops // 2) * dres
    max_bin = int(max_range / RANGE_BIN)
    det = _cfar_db(power_db, axis=1, win=8, guard=4, thr_db=15.0, mode='caso')
    det &= _cfar_db(power_db, axis=0, win=4, guard=2, thr_db=15.0, cyclic=True)
    # peak grouping: a local maximum along range and along Doppler
    up = np.roll(power_db, 1, axis=1); dn = np.roll(power_db, -1, axis=1)
    lf = np.roll(power_db, 1, axis=0); rt = np.roll(power_db, -1, axis=0)
    det &= (power_db >= up) & (power_db >= dn) & (power_db >= lf) & (power_db >= rt)
    det[:, max_bin:] = False
    det[:, :2] = False                                                               # DC / TX leakage bins
    det[np.abs(dop_bins) > max_speed, :] = False
    d_idx, r_idx = np.nonzero(det)
    if len(d_idx) == 0:
        return np.zeros((0, 5), dtype=np.float32)
    out = []
    noise_floor = np.median(power_db)
    for d, r in zip(d_idx, r_idx):
        x = rd[d, :, :, r]                                                           # (3 TX, 4 RX)
        k = d - n_loops // 2                                                         # signed Doppler bin
        comp = np.exp(-1j * 2 * np.pi * k / n_loops * np.arange(3) / 3)[:, None]     # TDM motion phase
        x = x * comp
        az_row = np.concatenate([x[0], x[2]])                                        # TX0, TX2: 8 elements
        el_row = x[1]                                                                # TX1, elevated, above az 2..5
        spec = np.fft.fftshift(np.fft.fft(az_row, 64))
        i = int(np.argmax(np.abs(spec)))
        sin_az = azimuth_sign * 2 * (i - 32) / 64
        phase = np.angle(np.sum(el_row * np.conj(az_row[2:6]) *
                                np.exp(-1j * np.pi * sin_az * azimuth_sign * 0)))
        sin_el = np.clip(elevation_sign * phase / np.pi, -1, 1)
        rr = r * RANGE_BIN
        cos_el = math.sqrt(max(0.0, 1 - sin_el ** 2))
        sa = float(np.clip(sin_az, -1, 1)); ca = math.sqrt(max(0.0, 1 - sa ** 2))
        out.append((rr * cos_el * ca, -rr * cos_el * sa, rr * sin_el, dop_bins[d], power_db[d, r] - noise_floor))
    return np.array(out, dtype=np.float32)
