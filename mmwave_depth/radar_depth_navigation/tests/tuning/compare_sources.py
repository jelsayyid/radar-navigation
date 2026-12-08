"""Occupancy grid while driving: the learned depth vs a classical radar point cloud, same recorded motion.

For a run recorded with record_raw (raw frames + odometry speed) and a bag with /odom, every frame
is turned into obstacle points by
  - model:        the learned depth exactly as live (motion notch 1.04 m while moving, floor 0.15 m,
                  overhead 1.0 m, near zone 0.45 m, +0.15 m range calibration), radar_node confirmations 2;
  - classical-64: classical_cloud.points (the AWR1843 demo chain, emulated) on all 64 loops, fed like
                  the radar's own cloud: radar_node's filter as in radar_navigation's live pipeline
                  (no floor cut, z -0.2..1.5 m, min range 0.15 m), confirmations 1 (its live default);
  - classical-16: the same on the first 16 loops only (Doppler resolution ~0.32 m/s, nearer the
                  demo's ~0.6 m/s);
then into radar_navigation.core Filter/Grid at the odometry pose of each capture. The grid is scored
like compare_grids.py: phantom cells in the free band between the robot and the obstacle
(|y| <= 0.6 m), and the nearest corridor cell against the start distance minus travel.

Usage: ~/mmwave_ros_env/bin/python compare_sources.py RAW_DIR BAG_DIR LABEL [--json OUT]
"""
import argparse
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.expanduser('~/mmwave_depth/radar_depth_navigation'))
from radar_depth_navigation.bundle import load_module                          # noqa: E402
from radar_depth_navigation.obstacles import FOOTPRINT, classify, mark_near, one_per_voxel, push_out  # noqa: E402
from radar_depth_navigation.rays import depth_points, ray_directions          # noqa: E402
from radar_navigation.core import Filter, Grid, Pose                           # noqa: E402
from radar_navigation.protocol import Frame                                    # noqa: E402
from classical_cloud import points as classical_points                        # noqa: E402
from compare_grids import load as load_bag                                     # noqa: E402
from tune2 import notch, RANGE_BIN                                             # noqa: E402

BUNDLE = os.path.expanduser('~/mmwave_depth/radar0_default_18h_32835901_step264329')
MOUNT = (0.10, 0.07, 0.19)
FRONT, HALF, BAND_HALF = FOOTPRINT[1], 0.26, 0.60


def model_points(model, directions, iq, notched):
    q = notch(iq, int(round(1.04 / RANGE_BIN)), 0.1) if notched else iq
    p = depth_points(model.predict(q), directions).reshape(-1, 3)
    base = p + np.array(MOUNT)
    label = classify(base, MOUNT[:2], 0.15, 1.0, 8.0, FOOTPRINT, 0.05)
    mark_near(label, p, 0.45)
    keep = np.flatnonzero(label == 0)
    keep = keep[one_per_voxel(base[keep], 0.05)]
    out = np.zeros((len(keep), 4), dtype=np.float32)
    out[:, :3] = push_out(p[keep], 0.15)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('raw_dir'); ap.add_argument('bag'); ap.add_argument('label'); ap.add_argument('--json', default='')
    args = ap.parse_args()
    run = load_module(BUNDLE, 'mmwave_depth')
    model = run.MmwaveDepth(BUNDLE, prefer='cuda')
    directions = ray_directions(model.azimuth, model.elevation)
    _, odom = load_bag(args.bag)
    ot = np.array([o[0] for o in odom]); speed = np.array([o[4] for o in odom])
    i0 = int(np.flatnonzero(speed > 0.02)[0])
    stop = next((k for k in range(i0, len(odom)) if abs(speed[k]) < 0.005 and ot[k] - ot[i0] > 1.0), len(odom) - 1)
    t0, t1 = ot[i0], ot[stop]
    pose = lambda t: odom[int(np.argmin(np.abs(ot - t)))][1:4]
    idx = [i for i in (json.loads(l) for l in open(os.path.join(args.raw_dir, 'index.jsonl'))) if i['speed'] is not None]
    idx = [i for i in idx if t0 - 4.0 <= i['timestamp'] <= t1 + 0.3]
    x_start = np.array(pose(t0)[:2])
    sources = {
        'model (live chain)': dict(conf=2, fn=lambda iq, i: model_points(model, directions, iq, i['notched'])),
        'classical-64 loops': dict(conf=1, fn=lambda iq, i: classical_points(iq, elevation_sign=-1.0)[:, :4]),
        'classical-16 loops': dict(conf=1, fn=lambda iq, i: classical_points(iq, loops=16, elevation_sign=-1.0)[:, :4]),
    }
    clouds = {name: [] for name in sources}
    for i in idx:
        iq = run.iq_from_iiqq(np.load(os.path.join(args.raw_dir, i['file'])))
        for name, src in sources.items():
            clouds[name].append(src['fn'](iq, i))
    results = {}
    for name, src in sources.items():
        filt = Filter(confirmations=src['conf'])
        grid = Grid()
        rows = []
        for k, (i, pts) in enumerate(zip(idx, clouds[name])):
            x, y, yaw = pose(i['timestamp'])
            c, s = math.cos(yaw), math.sin(yaw)
            rx, ry = x + c * MOUNT[0] - s * MOUNT[1], y + s * MOUNT[0] + c * MOUNT[1]
            frame = Frame('radar_front', int(i['timestamp'] * 1e9), k, [(-p[1], p[0], p[2], p[3]) for p in pts], {})
            filt.update(frame, Pose(rx, ry, yaw, MOUNT[2]))
            grid.update(filt.fresh, (rx, ry), i['timestamp'])
            now = i['timestamp'] + 0.3
            grid.expire(now, 1.5)
            vals = np.array(grid.values()).reshape(grid.height, grid.width)
            occ = np.argwhere(vals >= 65)
            gx = grid.origin[0] + (occ[:, 1] + 0.5) * grid.resolution
            gy = grid.origin[1] + (occ[:, 0] + 0.5) * grid.resolution
            x2, y2, yaw2 = pose(now)
            c2, s2 = math.cos(yaw2), math.sin(yaw2)
            bx, by = c2 * (gx - x2) + s2 * (gy - y2), -s2 * (gx - x2) + c2 * (gy - y2)
            corr = (bx >= FRONT) & (np.abs(by) <= HALF)
            rows.append(dict(t=now - t0, travel=float(np.hypot(x2 - x_start[0], y2 - x_start[1])) if now >= t0 else 0.0,
                             nearest=float(bx[corr].min() - FRONT) if corr.any() else math.inf, bx=bx, by=by,
                             points=len(pts)))
        before = [r for r in rows if r['t'] < 0]
        d0 = float(np.median([r['nearest'] for r in before]))
        res = dict(start_gap=d0, points_per_frame_rest=float(np.median([r['points'] for r in before])),
                   points_per_frame_driving=float(np.median([r['points'] for r in rows if 0.5 <= r['t'] <= t1 - t0])))
        res['series'] = [dict(t=round(r['t'], 3), travel=round(r['travel'], 4), expected=round(d0 - r['travel'], 4),
                              nearest=None if not math.isfinite(r['nearest']) else round(r['nearest'], 4),
                              band=int(((r['bx'] >= FRONT) & (r['bx'] < FRONT + d0 - r['travel'] - 0.25)
                                        & (np.abs(r['by']) <= BAND_HALF)).sum()))
                         for r in rows]
        # snapshots: occupied cells in the robot frame at rest, mid-drive and at the end of the drive
        res['snapshots'] = {}
        for ts in np.arange(-1.0, t1 - t0, 0.5):
            r = min(rows, key=lambda e: abs(e['t'] - ts))
            keep = (r['bx'] > -0.5) & (r['bx'] < 3.0) & (np.abs(r['by']) < 1.5)
            res['snapshots'][f'{ts:.1f}'] = dict(t=round(r['t'], 2),
                                                 cells=np.round(np.stack([r['bx'][keep], r['by'][keep]], 1), 3).tolist())
        for phase, sel in (('rest', before), ('driving', [r for r in rows if 0.5 <= r['t'] <= t1 - t0])):
            err, band = [], []
            for r in sel:
                expected = d0 - r['travel']
                err.append(r['nearest'] - expected)
                band.append(int(((r['bx'] >= FRONT) & (r['bx'] < FRONT + expected - 0.25) & (np.abs(r['by']) <= BAND_HALF)).sum()))
            err, band = np.array(err), np.array(band)
            fin = np.isfinite(err)
            res[phase] = dict(grids=len(sel), median_error=float(np.median(err[fin])) if fin.any() else None,
                              too_near=int((err[fin] < -0.25).sum()), band_median=float(np.median(band)),
                              band_max=int(band.max()), grids_with_band=int((band > 0).sum()),
                              obstacle_seen=int((fin & (np.abs(err) <= 0.3)).sum()))
        results[name] = res
        r, d = res['rest'], res['driving']
        print(f'{args.label:10s} {name:20s} start gap {d0:.2f} m | points/frame rest {res["points_per_frame_rest"]:.0f}, '
              f'driving {res["points_per_frame_driving"]:.0f} | REST: phantom cells median {r["band_median"]:.0f} max {r["band_max"]} '
              f'({r["grids_with_band"]}/{r["grids"]}) | DRIVING: phantom cells median {d["band_median"]:.0f} max {d["band_max"]} '
              f'({d["grids_with_band"]}/{d["grids"]}), nearest vs expected {d["median_error"]:+.2f} m, {d["too_near"]} too near, '
              f'obstacle seen within 0.3 m in {d["obstacle_seen"]}/{d["grids"]}')
    if args.json:
        json.dump(dict(label=args.label, drive_s=float(t1 - t0), results=results), open(args.json, 'w'), indent=1)


if __name__ == '__main__':
    main()
