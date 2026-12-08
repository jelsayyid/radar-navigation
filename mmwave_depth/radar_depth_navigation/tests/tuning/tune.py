"""Offline tuning of the ego-motion Doppler correction on raw frames recorded while driving.

Usage: ~/mmwave_ros_env/bin/python tune.py RAW_DIR START_GAP [--out results.json]
RAW_DIR: radar_depth record_raw output (index.jsonl + frame_*.npy, raw = uncorrected).
START_GAP: corridor gap (m) the model reported at rest just before the run started.
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.expanduser('~/mmwave_depth/radar_depth_navigation'))
from radar_depth_navigation.approach import corridor_gap                       # noqa: E402
from radar_depth_navigation.bundle import load_module                          # noqa: E402
from radar_depth_navigation.ego_doppler import ChirpTiming                     # noqa: E402
from radar_depth_navigation.obstacles import FOOTPRINT, classify, mark_near    # noqa: E402
from radar_depth_navigation.rays import depth_points, ray_directions          # noqa: E402

BUNDLE = os.path.expanduser('~/mmwave_depth/radar0_default_18h_32835901_step264329')
MOUNT = np.array([0.10, 0.07, 0.19])


def corrected(iq, speed, timing, mode, sign=1, k=1.0, background=None):
    if mode == 'none' or speed == 0:
        return iq
    ramp = np.exp(1j * sign * 4 * np.pi * k * speed * timing.times / timing.wavelength).astype(np.complex64)
    ramp = ramp[:, :, None, None]
    if mode == 'global':
        return (iq * ramp).astype(np.complex64)
    b = background[None]                                   # radar-fixed part, same in every chirp
    q = (b + (iq - b) * ramp).astype(np.complex64)
    if mode == 'bgnotch':
        q = notch(q, NOTCH[0], NOTCH[1])
    return q


NOTCH = [12, 0.1]          # range bins below which non-zero Doppler is attenuated, attenuation


def notch(q, range_bins, attenuation):
    """Attenuate every non-zero-Doppler bin at ranges below range_bins (0.0432 m each), exactly
    invertibly: range FFT, Doppler FFT, scale, inverse FFTs back to I/Q."""
    rd = np.fft.fft(np.fft.fft(q, axis=3), axis=0)
    rd[1:, :, :, :range_bins] *= attenuation
    return np.fft.ifft(np.fft.ifft(rd, axis=0), axis=3).astype(np.complex64)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('raw_dir'); ap.add_argument('start_gap', type=float)
    ap.add_argument('--out', default='')
    args = ap.parse_args()
    run = load_module(BUNDLE, 'mmwave_depth')
    model = run.MmwaveDepth(BUNDLE, prefer='cuda')
    timing = ChirpTiming.from_profile(json.load(open(os.path.join(BUNDLE, 'radar_profile.json'))))
    directions = ray_directions(model.azimuth, model.elevation)
    idx = [json.loads(l) for l in open(os.path.join(args.raw_dir, 'index.jsonl'))]
    idx = [i for i in idx if i['speed'] is not None]
    moving = [i for i in idx if i['speed'] > 0.02]
    t_first = moving[0]['timestamp']
    rest_before = [i for i in idx if i['timestamp'] < t_first and abs(i['speed']) < 0.005][-12:]
    load = lambda i: run.iq_from_iiqq(np.load(os.path.join(args.raw_dir, i['file'])))
    iq_moving = [load(i) for i in moving]
    chirp_means = np.stack([q.mean(axis=0) for q in iq_moving])            # (n, tx, rx, samples)
    b_rest = np.stack([load(i).mean(axis=0) for i in rest_before]).mean(axis=0)
    n = len(moving)
    # travel since the start, from the recorded odometry speeds (trapezoid), at each moving frame
    times = np.array([i['timestamp'] for i in idx]); speeds = np.array([i['speed'] for i in idx])
    travel_all = np.concatenate([[0], np.cumsum(0.5 * (speeds[1:] + speeds[:-1]) * np.diff(times))])
    travel_all -= np.interp(t_first - 0.25, times, travel_all)              # zero just before motion
    expected = [args.start_gap - np.interp(i['timestamp'], times, travel_all) for i in moving]

    def score(mode, sign=1, k=1.0, b_source='loo'):
        s1, s2, zero, gaps = [], [], [], []
        for j, (i, iq) in enumerate(zip(moving, iq_moving)):
            if b_source == 'loo':
                b = (chirp_means.sum(axis=0) - chirp_means[j]) / (n - 1)
            else:
                b = b_rest
            q = corrected(iq, i['speed'], timing, mode, sign, k, b)
            depth = model.predict(q)
            d = depth[np.isfinite(depth)]
            step = np.round(d / model.range_bin_m - 0.5)
            s1.append(int((step == 1).sum())); s2.append(int((step == 2).sum()))
            rd = np.fft.fftshift(np.fft.fft(np.fft.fft(q, axis=3), axis=0), axes=0)
            p = (np.abs(rd[:, :, :, 4:12]) ** 2).sum(axis=(1, 2, 3))
            zero.append(float(p[32] / p.sum()))
            # the live obstacle chain: rays -> radar_link points -> base -> labels -> corridor gap
            pts = depth_points(depth, directions).reshape(-1, 3)
            base = pts + MOUNT
            label = classify(base, MOUNT[:2], 0.15, 1.0, 8.0, FOOTPRINT, 0.05)
            mark_near(label, pts, 0.45)
            kept = base[label == 0]
            gaps.append(corridor_gap(kept, FOOTPRINT[1], 0.26)[0])
        s1, s2, gaps = np.array(s1), np.array(s2), np.array(gaps)
        err = gaps - np.array(expected)
        finite = np.isfinite(err)
        return dict(s1_median=float(np.median(s1)), s1_max=int(s1.max()), s1_frames_over_100=int((s1 > 100).sum()),
                    s2_median=float(np.median(s2)), zero_doppler=float(np.median(zero)),
                    gap_err_median=float(np.median(err[finite])) if finite.any() else None,
                    gap_abs_err_median=float(np.median(np.abs(err[finite]))) if finite.any() else None,
                    false_near=int((err[finite] < -0.25).sum()), lost=int((~finite).sum()) + int((err[finite] > 0.25).sum()))

    variants = [('none', 'none', 1, 1.0, 'loo'), ('bg +1 k=1.0', 'bg', 1, 1.0, 'loo')]
    for rb, att in ((12, 0.3), (12, 0.1), (12, 0.0), (18, 0.1), (18, 0.0), (24, 0.1)):
        variants.append((f'bg+notch <{rb * 0.0432:.2f}m x{att}', ('bgnotch', rb, att), 1, 1.0, 'loo'))
    print(f'{n} moving frames (speed median {np.median([i["speed"] for i in moving]):.3f} m/s), start gap {args.start_gap} m, '
          f'expected end gap {expected[-1]:.3f} m; B from the other moving frames (leave-one-out) unless noted')
    print(f'{"variant":26s} | step-1 rays med/max  >100 | step-2 med | near zero-Dopp | gap err med  |err| | false-near  lost')
    results = {}
    for name, mode, sign, k, src in variants:
        if isinstance(mode, tuple):
            NOTCH[:] = mode[1:]; mode = mode[0]
        r = score(mode, sign, k, src)
        results[name] = r
        print(f'{name:26s} | {r["s1_median"]:7.0f} {r["s1_max"]:6d} {r["s1_frames_over_100"]:4d}/{n} | {r["s2_median"]:7.0f} | '
              f'{r["zero_doppler"]:.3f}          | {r["gap_err_median"] if r["gap_err_median"] is not None else float("nan"):+.3f} '
              f'{r["gap_abs_err_median"] if r["gap_abs_err_median"] is not None else float("nan"):.3f} | {r["false_near"]:4d}  {r["lost"]:4d}')
    if args.out:
        json.dump(dict(raw_dir=args.raw_dir, start_gap=args.start_gap, n_moving=n, results=results), open(args.out, 'w'), indent=1)


if __name__ == '__main__':
    main()
