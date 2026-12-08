"""Phantom obstacles in radar_node's occupancy grid at rest vs while driving, from a recorded bag.

Works for any input radar_node was fed (the radar's own point cloud or the learned depth), so the
two can be compared with one yardstick. Uses the first straight drive in the bag (odometry speed
> 0.02 m/s) and the grids published in the 3 s before it.

Per grid, in the robot frame at the grid's time:
- nearest: distance from the robot front (x 0.11) to the nearest occupied cell in the corridor
  |y| <= 0.26; expected = nearest at rest before the drive minus odometry travel;
- free band: occupied cells between the front and (expected - 0.25 m), |y| <= 0.6 m: floor that
  is free in the scene (operator photo), so every cell there is a phantom.

Usage: python3 compare_grids.py BAG_DIR LABEL [--json OUT]
"""
import argparse
import json
import math

import numpy as np
import rosbag2_py
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.serialization import deserialize_message

FRONT, HALF, BAND_HALF = 0.11, 0.26, 0.60


def load(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/radar_front/occupancy', '/odom']))
    grids, odom = [], []
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == '/odom':
            m = deserialize_message(data, Odometry); q = m.pose.pose.orientation
            odom.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x,
                         m.pose.pose.position.y, 2 * math.atan2(q.z, q.w), m.twist.twist.linear.x))
        else:
            m = deserialize_message(data, OccupancyGrid)
            grids.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.info.resolution, m.info.origin.position.x,
                          m.info.origin.position.y, np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)))
    odom.sort(); grids.sort(key=lambda g: g[0])
    return grids, odom


def analyse(bag, label):
    grids, odom = load(bag)
    ot = np.array([o[0] for o in odom]); speed = np.array([o[4] for o in odom])
    moving = np.flatnonzero(speed > 0.02)
    i0 = moving[0]
    stop = next((k for k in range(i0, len(odom)) if abs(speed[k]) < 0.005 and ot[k] - ot[i0] > 1.0), len(odom) - 1)
    t0, t1 = ot[i0], ot[stop]
    pose = lambda t: odom[int(np.argmin(np.abs(ot - t)))][1:4]
    rows = []
    for t, res, ox, oy, data in grids:
        if not t0 - 3.0 <= t <= t1 + 0.5:
            continue
        x, y, yaw = pose(t)
        occ = np.argwhere(data >= 65)
        gx, gy = ox + (occ[:, 1] + 0.5) * res, oy + (occ[:, 0] + 0.5) * res
        c, s = math.cos(yaw), math.sin(yaw)
        bx, by = c * (gx - x) + s * (gy - y), -s * (gx - x) + c * (gy - y)
        corr = (bx >= FRONT) & (np.abs(by) <= HALF)
        nearest = float(bx[corr].min() - FRONT) if corr.any() else math.inf
        rows.append(dict(t=t - t0, x=x, y=y, nearest=nearest, bx=bx, by=by, occupied=int(len(occ))))
    before = [r for r in rows if r['t'] < 0]
    d0 = float(np.median([r['nearest'] for r in before]))
    x0 = np.array(pose(t0)[:2])
    out = {'label': label, 'start_gap': d0, 'drive_s': round(t1 - t0, 2)}
    for name, sel in (('at rest before', [r for r in rows if r['t'] < 0]), ('driving', [r for r in rows if 0.5 <= r['t'] <= t1 - t0])):
        err, band, near = [], [], []
        for r in sel:
            travel = float(np.hypot(r['x'] - x0[0], r['y'] - x0[1])) if r['t'] >= 0 else 0.0
            expected = d0 - travel
            err.append(r['nearest'] - expected)
            inband = (r['bx'] >= FRONT) & (r['bx'] < FRONT + expected - 0.25) & (np.abs(r['by']) <= BAND_HALF)
            band.append(int(inband.sum()))
            near.append(r['nearest'] < expected - 0.25)
        err, band = np.array(err), np.array(band)
        fin = np.isfinite(err)
        out[name] = dict(grids=len(sel), median_error=float(np.median(err[fin])) if fin.any() else None,
                         grids_too_near=int(np.sum(near)), free_band_cells_median=float(np.median(band)) if len(band) else None,
                         free_band_cells_max=int(band.max()) if len(band) else None, grids_with_band_cells=int((band > 0).sum()))
        o = out[name]
        print(f'{label:34s} {name:15s} {o["grids"]:3d} grids | nearest vs expected: median {o["median_error"]:+.2f} m, '
              f'{o["grids_too_near"]:3d} grids > 0.25 m too near | phantom cells in the free band: median '
              f'{o["free_band_cells_median"]:.0f}, max {o["free_band_cells_max"]}, in {o["grids_with_band_cells"]} grids')
    return out


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('bag'); ap.add_argument('label'); ap.add_argument('--json', default='')
    a = ap.parse_args()
    res = analyse(a.bag, a.label)
    if a.json:
        json.dump(res, open(a.json, 'w'), indent=1)
