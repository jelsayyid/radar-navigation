"""Stationary live check: what the learned depth and the classical point cloud each see ahead.

Run with obstacles.launch.py classical:=true (or approach.launch.py ... classical:=true) up. Samples
for --seconds, then prints per source the corridor gap (robot front x 0.11 to the nearest obstacle
point with |y| <= 0.26 m, base_footprint, from the radar mount in radar_navigation's
config/radar_mount.yaml) and how often it is seen; for the classical cloud also its strongest
detections ahead (range, azimuth, height above the floor, SNR). Writes the samples as JSON.

Usage: python3 live_sources.py [--seconds 10] [--json OUT]
"""
import argparse
import json
import math
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

from radar_depth_navigation.obstacle_node import cloud_xyz

FRONT, HALF = 0.11, 0.26


def fields(msg, names):
    dtype = np.dtype({'names': names, 'formats': ['<f4'] * len(names),
                      'offsets': [next(f.offset for f in msg.fields if f.name == n) for n in names],
                      'itemsize': msg.point_step})
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)[:msg.width * msg.height * msg.point_step]
    return np.stack([raw.view(dtype)[n] for n in names], -1) if len(raw) else np.zeros((0, len(names)))


class Sampler(Node):
    def __init__(self, mount):
        super().__init__('live_sources')
        self.mount = np.array([mount['x'], mount['y'], mount['z']])
        self.gaps = {'depth': [], 'classical': []}
        self.detections, self.status = [], None
        self.create_subscription(PointCloud2, '/radar/depth/obstacles', lambda m: self.gap('depth', m), 10)
        self.create_subscription(PointCloud2, '/radar/classical/obstacles', lambda m: self.gap('classical', m), 10)
        self.create_subscription(PointCloud2, '/radar/classical/points', self.raw, 10)
        self.create_subscription(String, '/radar/depth/status', lambda m: setattr(self, 'status', json.loads(m.data)), 10)

    def gap(self, name, msg):
        p = cloud_xyz(msg).reshape(-1, 3) + self.mount
        c = (p[:, 0] >= FRONT) & (np.abs(p[:, 1]) <= HALF)
        self.gaps[name].append(float(p[c, 0].min() - FRONT) if c.any() else math.inf)

    def raw(self, msg):
        q = fields(msg, ['x', 'y', 'z', 'doppler', 'snr'])
        for x, y, z, d, s in q:
            bx, by, bz = x + self.mount[0], y + self.mount[1], z + self.mount[2]
            if bx >= FRONT and abs(by) <= 1.0 and math.hypot(x, y) <= 4.0:
                self.detections.append(dict(range=float(math.sqrt(x * x + y * y + z * z)), gap=float(bx - FRONT),
                                            y=float(by), height=float(bz), az_deg=float(math.degrees(math.atan2(y, x))),
                                            doppler=float(d), snr=float(s)))
        self.detections.append(None)        # frame separator


def summary(values):
    fin = np.array([v for v in values if math.isfinite(v)])
    if not len(values):
        return 'no clouds'
    return (f'{len(values)} clouds, obstacle in the corridor in {len(fin)}/{len(values)}'
            + (f'; gap median {np.median(fin):.2f} m (p10 {np.percentile(fin, 10):.2f}, p90 {np.percentile(fin, 90):.2f})'
               if len(fin) else ''))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=10.0)
    ap.add_argument('--json', default='')
    a = ap.parse_args()
    mount = yaml.safe_load((Path(get_package_share_directory('radar_navigation')) / 'config/radar_mount.yaml').read_text())
    rclpy.init()
    node = Sampler(mount)
    end = time.monotonic() + a.seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    frames = sum(1 for d in node.detections if d is None)
    dets = [d for d in node.detections if d is not None]
    print(f'learned depth   : {summary(node.gaps["depth"])}')
    print(f'classical cloud : {summary(node.gaps["classical"])}')
    print(f'classical detections ahead (x > front, |y| <= 1 m, range <= 4 m): {len(dets)} in {frames} frames')
    # group by 5 cm of range and 10 deg of azimuth: the persistent reflectors
    groups = {}
    for d in dets:
        groups.setdefault((round(d['range'] / 0.05), round(d['az_deg'] / 10)), []).append(d)
    rows = sorted(groups.values(), key=lambda g: -len(g))[:8]
    for g in rows:
        m = lambda k: float(np.median([d[k] for d in g]))
        print(f'  seen in {len(g):3d}/{frames} frames: range {m("range"):.2f} m, gap from the front {m("gap"):.2f} m, '
              f'azimuth {m("az_deg"):+.0f} deg (y {m("y"):+.2f} m), height {m("height"):+.2f} m, SNR {m("snr"):.0f} dB, '
              f'Doppler {m("doppler"):+.2f} m/s')
    if node.status:
        s = node.status
        print(f'radar_depth: radar {s.get("radar_hz")} Hz, incomplete frames {s.get("incomplete_frames")}, depth '
              f'{s.get("depth_hz")} Hz ({s.get("model_ms")} ms, latency {s.get("latency_ms")} ms); classical {s.get("classical")}')
    if a.json:
        json.dump(dict(gaps=node.gaps, detections=node.detections, status=node.status), open(a.json, 'w'))
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
