"""Second sweep: notch alone vs background-preserving correction + notch, sensitivity, and at rest.

Usage: ~/mmwave_ros_env/bin/python tune2.py RAW_DIR START_GAP [--out results.json]
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.expanduser('~/mmwave_depth/radar_depth_navigation'))
from radar_depth_navigation.approach import corridor_gap                       # noqa: E402
from radar_depth_navigation.bundle import load_module                          # noqa: E402
from radar_depth_navigation.ego_doppler import ChirpTiming                     # noqa: E402
from radar_depth_navigation.obstacles import FOOTPRINT, classify, mark_near    # noqa: E402
from radar_depth_navigation.rays import depth_points, ray_directions          # noqa: E402

BUNDLE = os.path.expanduser('~/mmwave_depth/radar0_default_18h_32835901_step264329')
MOUNT = np.array([0.10, 0.07, 0.19])
RANGE_BIN = 0.0432


def notch(q, range_bins, attenuation):
    rd = np.fft.fft(np.fft.fft(q, axis=3), axis=0)
    rd[1:, :, :, :range_bins] *= attenuation
    return np.fft.ifft(np.fft.ifft(rd, axis=0), axis=3).astype(np.complex64)


def correct(iq, speed, timing, bg, k, notch_m, att, background):
    q = iq
    if bg and speed:
        ramp = np.exp(1j * 4 * np.pi * k * speed * timing.times / timing.wavelength).astype(np.complex64)[:, :, None, None]
        b = background[None]
        q = (b + (q - b) * ramp).astype(np.complex64)
    if notch_m:
        q = notch(q, int(round(notch_m / RANGE_BIN)), att)
    return q


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('raw_dir'); ap.add_argument('start_gap', type=float); ap.add_argument('--out', default='')
    args = ap.parse_args()
    run = load_module(BUNDLE, 'mmwave_depth')
    model = run.MmwaveDepth(BUNDLE, prefer='cuda')
    timing = ChirpTiming.from_profile(json.load(open(os.path.join(BUNDLE, 'radar_profile.json'))))
    directions = ray_directions(model.azimuth, model.elevation)
    idx = [i for i in (json.loads(l) for l in open(os.path.join(args.raw_dir, 'index.jsonl'))) if i['speed'] is not None]
    moving = [i for i in idx if i['speed'] > 0.02]
    t0, t1 = moving[0]['timestamp'], moving[-1]['timestamp']
    rest = ([i for i in idx if i['timestamp'] < t0 and abs(i['speed']) < 0.005][-8:]
            + [i for i in idx if i['timestamp'] > t1 + 1.0 and abs(i['speed']) < 0.005][:8])
    load = lambda i: run.iq_from_iiqq(np.load(os.path.join(args.raw_dir, i['file'])))
    iq_m = [load(i) for i in moving]; iq_r = [load(i) for i in rest]
    cms = np.stack([q.mean(axis=0) for q in iq_m]); n = len(moving)
    times = np.array([i['timestamp'] for i in idx]); speeds = np.array([i['speed'] for i in idx])
    travel = np.concatenate([[0], np.cumsum(0.5 * (speeds[1:] + speeds[:-1]) * np.diff(times))])
    travel -= np.interp(t0 - 0.25, times, travel)
    exp_m = [args.start_gap - np.interp(i['timestamp'], times, travel) for i in moving]

    def chain(depth):
        pts = depth_points(depth, directions).reshape(-1, 3); base = pts + MOUNT
        label = classify(base, MOUNT[:2], 0.15, 1.0, 8.0, FOOTPRINT, 0.05); mark_near(label, pts, 0.45)
        return corridor_gap(base[label == 0], FOOTPRINT[1], 0.26)[0]

    def steps(depth):
        d = depth[np.isfinite(depth)]; s = np.round(d / model.range_bin_m - 0.5)
        return int((s == 1).sum()), int((s == 2).sum())

    def run_set(frames, iqs, bg, k, notch_m, att, at_rest):
        s1, s2, gaps = [], [], []
        for j, (i, q) in enumerate(zip(frames, iqs)):
            b = (cms.sum(axis=0) - cms[j]) / (n - 1) if not at_rest else cms.mean(axis=0)
            depth = model.predict(correct(q, 0.0 if at_rest else i['speed'], timing, bg, k, notch_m, att, b))
            a, c = steps(depth); s1.append(a); s2.append(c); gaps.append(chain(depth))
        return np.array(s1), np.array(s2), np.array(gaps)

    # reference at rest: no correction
    r1_ref, r2_ref, rg_ref = run_set(rest, iq_r, False, 1, 0, 1, True)
    variants = [('notch <1.17 x0.1', False, 1.0, 1.17, 0.1), ('notch <1.30 x0.1', False, 1.0, 1.30, 0.1)]
    print(f'{n} moving frames, {len(rest)} at rest (before and after). At rest without correction: step-1 max {r1_ref.max()}, '
          f'step-2 median {np.median(r2_ref):.0f}, corridor gaps {np.round(rg_ref, 3).tolist()}')
    print(f'{"variant":26s} | MOVING step-1 med/max >100 | step-2 med | gap |err| med false-near lost || AT REST (notch applied) step-1 max, step-2 med, max gap change')
    out = {}
    for name, bg, k, nm, att in variants:
        s1, s2, g = run_set(moving, iq_m, bg, k, nm, att, False)
        err = g - np.array(exp_m); f = np.isfinite(err)
        r1, r2, rg = r1_ref, r2_ref, rg_ref                                  # deployed: no notch at rest
        dg = np.nanmax(np.abs(rg - rg_ref)) if np.isfinite(rg).all() else float('nan')
        out[name] = dict(s1_med=float(np.median(s1)), s1_max=int(s1.max()), over100=int((s1 > 100).sum()),
                         s2_med=float(np.median(s2)), abs_err=float(np.median(np.abs(err[f]))),
                         false_near=int((err[f] < -0.25).sum()), lost=int((~f).sum() + (err[f] > 0.25).sum()),
                         rest_s1_max=int(r1.max()), rest_s2_med=float(np.median(r2)), rest_gap_change=float(dg))
        o = out[name]
        print(f'{name:26s} | {o["s1_med"]:6.0f} {o["s1_max"]:5d} {o["over100"]:3d}/{n} | {o["s2_med"]:6.0f} | {o["abs_err"]:.3f} {o["false_near"]:4d} {o["lost"]:4d} '
              f'|| {o["rest_s1_max"]:4d} {o["rest_s2_med"]:6.0f} {o["rest_gap_change"]:.3f}')
    if args.out:
        json.dump(out, open(args.out, 'w'), indent=1)


if __name__ == '__main__':
    main()
