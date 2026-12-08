"""Rebuild radar_node's occupancy grid offline from recorded raw frames, per correction variant.

Same chain as live: model -> rays -> classify (floor 0.15, overhead 1.0, far 8, robot) + mark_near (0.45 m)
-> one point per 5 cm voxel -> radar_navigation.core Filter (0.15 m voxels, 0.5 s window, confirmations)
at the odometry pose of the capture time -> Grid (0.1 m cells, ttl 1.5 s). Scores the distance from the
robot front to the nearest occupied corridor cell against odometry (start distance minus travel).

Usage: ~/mmwave_ros_env/bin/python grid_replay.py RAW_DIR ODOM_JSON START_UNIX [--out results.json]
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
from radar_depth_navigation.obstacles import FOOTPRINT, classify, mark_near, one_per_voxel  # noqa: E402
from radar_depth_navigation.rays import depth_points, ray_directions          # noqa: E402
from radar_navigation.core import Filter, Grid, Pose                           # noqa: E402
from radar_navigation.protocol import Frame                                    # noqa: E402
from tune2 import notch, RANGE_BIN                                             # noqa: E402

BUNDLE = os.path.expanduser('~/mmwave_depth/radar0_default_18h_32835901_step264329')
MOUNT = (0.10, 0.07, 0.19)
FRONT, HALF = FOOTPRINT[1], 0.26


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('raw_dir'); ap.add_argument('odom_json'); ap.add_argument('start', type=float)
    ap.add_argument('--out', default='')
    args = ap.parse_args()
    run = load_module(BUNDLE, 'mmwave_depth')
    model = run.MmwaveDepth(BUNDLE, prefer='cuda')
    directions = ray_directions(model.azimuth, model.elevation)
    odom = json.load(open(args.odom_json))                          # [(t rel. start, x, y, yaw)]
    ot = np.array([o[0] for o in odom])

    def robot(t):
        i = int(np.argmin(np.abs(ot - t))); return odom[i][1:]

    idx = [i for i in (json.loads(l) for l in open(os.path.join(args.raw_dir, 'index.jsonl'))) if i['speed'] is not None]
    idx = [i for i in idx if -6 <= i['timestamp'] - args.start <= 22]
    raws = {i['file']: np.load(os.path.join(args.raw_dir, i['file'])) for i in idx}
    moving_t = [i['timestamp'] - args.start for i in idx if i['speed'] > 0.02]
    drive = (min(moving_t), max(moving_t))

    def obstacle_points(depth):
        pts = depth_points(depth, directions).reshape(-1, 3)
        base = pts + np.array(MOUNT)
        label = classify(base, MOUNT[:2], 0.15, 1.0, 8.0, FOOTPRINT, 0.05)
        mark_near(label, pts, 0.45)
        keep = np.flatnonzero(label == 0)
        keep = keep[one_per_voxel(base[keep], 0.05)]
        return pts[keep]                                            # radar_link, as depth_obstacles publishes

    def depths(notch_m):
        out = []
        for i in idx:
            q = run.iq_from_iiqq(raws[i['file']])
            if notch_m and abs(i['speed']) > 0.01:
                q = notch(q, int(round(notch_m / RANGE_BIN)), 0.1)
            out.append(model.predict(q))
        return out

    results = {}
    x_start = robot(drive[0] - 0.3)[0]
    combos = json.loads(os.environ.get('COMBOS', '[[0.0, [1, 2]], [0.91, [1, 2]], [1.04, [1, 2]]]'))
    for notch_m, confs in combos:
        dmaps = depths(notch_m)
        clouds = [obstacle_points(d) for d in dmaps]
        for conf in confs:
            filt, grid = Filter(confirmations=conf), Grid()
            series = []
            for k, (i, pts) in enumerate(zip(idx, clouds)):
                t = i['timestamp'] - args.start
                x, y, yaw = robot(t)
                c, s = math.cos(yaw), math.sin(yaw)
                rx, ry = x + c * MOUNT[0] - s * MOUNT[1], y + s * MOUNT[0] + c * MOUNT[1]
                frame = Frame('radar_front', int(i['timestamp'] * 1e9), k, [(-p[1], p[0], p[2], 0.0) for p in pts], {})
                filt.update(frame, Pose(rx, ry, yaw, MOUNT[2]))
                grid.update(filt.fresh, (rx, ry), i['timestamp'])
                now = t + 0.30                                       # radar_node sees the cloud ~0.3 s later
                grid.expire(i['timestamp'] + 0.30, 1.5)
                vals = np.array(grid.values()).reshape(grid.height, grid.width)
                occ = np.argwhere(vals >= 65)
                gx = grid.origin[0] + (occ[:, 1] + 0.5) * grid.resolution
                gy = grid.origin[1] + (occ[:, 0] + 0.5) * grid.resolution
                x2, y2, yaw2 = robot(now)
                c2, s2 = math.cos(yaw2), math.sin(yaw2)
                bx = c2 * (gx - x2) + s2 * (gy - y2); by = -s2 * (gx - x2) + c2 * (gy - y2)
                corr = (np.abs(by) <= HALF) & (bx >= FRONT)
                nearest = float(bx[corr].min() - FRONT) if corr.any() else math.nan
                series.append((now, x2, nearest, int(len(occ))))
            arr = np.array(series)
            before = arr[arr[:, 0] < drive[0]]
            d0 = float(np.nanmedian(before[:, 2]))
            during = arr[(arr[:, 0] > drive[0] + 0.3) & (arr[:, 0] < drive[1])]
            expected = d0 - (during[:, 1] - x_start)
            dev = during[:, 2] - expected
            ok = np.isfinite(dev)
            name = f'notch {notch_m:.2f} m, confirmations {conf}' if notch_m else f'no notch, confirmations {conf}'
            results[name] = dict(start=d0, median_dev=float(np.median(dev[ok])), too_near=int((dev[ok] < -0.25).sum()),
                                 n=int(ok.sum()), worst=float(dev[ok].min()), lost=int((~ok).sum() + (dev[ok] > 0.25).sum()),
                                 end=float(arr[-1, 2]),
                                 series=[[round(float(v), 4) if np.isfinite(v) else None for v in row] for row in arr[:, :3]],
                                 drive=list(drive), x_start=float(x_start))
            r = results[name]
            print(f'{name:32s} | start {r["start"]:.2f} m | while driving: median {r["median_dev"]:+.2f} m, '
                  f'> 0.25 m too near {r["too_near"]:2d}/{r["n"]} grids, worst {r["worst"]:+.2f} m, lost {r["lost"]} | end {r["end"]:.2f} m')
    if args.out:
        json.dump(results, open(args.out, 'w'), indent=1)


if __name__ == '__main__':
    main()
