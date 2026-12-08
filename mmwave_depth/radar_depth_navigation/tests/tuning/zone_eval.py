"""Can the ignored near zone (min_depth) shrink now that the motion notch is on?

For each recorded run: every frame through the model (motion notch while moving), then the live
obstacle chain with min_depth = each candidate, then the corridor gap per frame, moved to the
robot's pose by odometry travel, and the controller's 2-of-3 confirmed gap. A false near reading
is a gap more than 0.25 m shorter than expected (at-rest start gap minus travel).

Usage: ~/mmwave_ros_env/bin/python zone_eval.py RAW_DIR START_GAP [RAW_DIR START_GAP ...]
"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.expanduser('~/mmwave_depth/radar_depth_navigation'))
from radar_depth_navigation.approach import confirmed_gap, corridor_gap        # noqa: E402
from radar_depth_navigation.bundle import load_module                          # noqa: E402
from radar_depth_navigation.obstacles import FOOTPRINT, classify, mark_near    # noqa: E402
from radar_depth_navigation.rays import depth_points, ray_directions          # noqa: E402
from tune2 import notch, RANGE_BIN                                             # noqa: E402

BUNDLE = os.path.expanduser('~/mmwave_depth/radar0_default_18h_32835901_step264329')
MOUNT = np.array([0.10, 0.07, 0.19])
ZONES = (0.45, 0.35, 0.30, 0.20)


def main():
    args = sys.argv[1:]
    run = load_module(BUNDLE, 'mmwave_depth')
    model = run.MmwaveDepth(BUNDLE, prefer='cuda')
    directions = ray_directions(model.azimuth, model.elevation)
    print(f'{"run":28s} {"zone":>5s} | single-frame false near / frames | 2-of-3 false near | end-of-drive confirmed gap vs expected')
    for raw_dir, start_gap in zip(args[0::2], map(float, args[1::2])):
        idx = [i for i in (json.loads(l) for l in open(os.path.join(raw_dir, 'index.jsonl'))) if i['speed'] is not None]
        moving = [k for k, i in enumerate(idx) if i['speed'] > 0.02]
        k0, k1 = moving[0], moving[-1]
        times = np.array([i['timestamp'] for i in idx]); speeds = np.array([i['speed'] for i in idx])
        travel = np.concatenate([[0], np.cumsum(0.5 * (speeds[1:] + speeds[:-1]) * np.diff(times))])
        travel -= travel[max(k0 - 1, 0)]
        pts_all = []
        for k in range(max(k0 - 3, 0), k1 + 1):
            i = idx[k]
            q = run.iq_from_iiqq(np.load(os.path.join(raw_dir, i['file'])))
            if abs(i['speed']) > 0.01:
                q = notch(q, int(round(1.04 / RANGE_BIN)), 0.1)
            pts_all.append((k, depth_points(model.predict(q), directions).reshape(-1, 3)))
        for zone in ZONES:
            gaps = {}
            for k, pts in pts_all:
                base = pts + MOUNT
                label = classify(base, MOUNT[:2], 0.15, 1.0, 8.0, FOOTPRINT, 0.05)
                mark_near(label, pts, zone)
                gaps[k] = corridor_gap(base[label == 0], FOOTPRINT[1], 0.26)[0]
            single, confirmed, n = 0, 0, 0
            last_conf, last_exp = None, None
            for k in range(k0, k1 + 1):
                expected = start_gap - travel[k]
                n += 1
                single += gaps[k] < expected - 0.25
                window = [gaps[j] - (travel[k] - travel[j]) for j in (k - 2, k - 1, k) if j in gaps]
                c = confirmed_gap(window, 2)
                confirmed += c < expected - 0.25
                last_conf, last_exp = c, expected
            print(f'{os.path.basename(os.path.dirname(raw_dir)):28s} {zone:5.2f} | {single:3d} / {n:3d} | {confirmed:3d} '
                  f'| {last_conf:.2f} vs {last_exp:.2f} m')


if __name__ == '__main__':
    main()
