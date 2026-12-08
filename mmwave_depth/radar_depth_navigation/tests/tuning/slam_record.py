"""Record a slam_toolbox replay: the map, and the odometry and SLAM trajectories. Used by slam_replay.sh.

Usage: python3 slam_record.py OUT_DIR   (sim time: run while a bag plays with --clock; stop with SIGINT)

Samples every 0.1 s of wall time:
- odometry pose: odom -> base_footprint (the newest transform);
- SLAM correction: map -> odom (the newest, from slam_toolbox), so the SLAM pose is map -> odom
  composed with the odometry pose.
Counts the scans on radar/depth/scan and the pose-graph vertices slam_toolbox shows on
/slam_toolbox/graph_visualization (the scans it actually added). On SIGINT it writes
summary.json, trajectory.csv, map.npy (+ map_info.json) and map.png (map with both paths).
"""
import csv
import json
import math
import os
import signal
import sys
import threading

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.clock import Clock
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import MarkerArray


def planar(tf):
    t, q = tf.transform.translation, tf.transform.rotation
    return t.x, t.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """Planar pose a (frame <- child) composed with b (child <- grandchild)."""
    x, y, th = a
    return (x + b[0] * math.cos(th) - b[1] * math.sin(th),
            y + b[0] * math.sin(th) + b[1] * math.cos(th), wrap(th + b[2]))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Recorder(Node):
    def __init__(self):
        super().__init__('slam_record', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(LaserScan, '/radar/depth/scan', self.on_scan, 10)
        self.create_subscription(MarkerArray, '/slam_toolbox/graph_visualization', self.on_graph, 10)
        self.map = None
        self.scans = 0
        self.vertices = 0
        self.rows = []
        self.create_timer(0.1, self.sample, clock=Clock())   # wall clock: sample even if /clock stalls

    def on_map(self, msg):
        self.map = msg

    def on_scan(self, msg):
        self.scans += 1

    def on_graph(self, msg):
        # one sphere per pose-graph vertex (slam_toolbox's visualization); edges are line markers
        self.vertices = max(self.vertices, sum(1 for m in msg.markers if m.type == m.SPHERE))

    def sample(self):
        try:
            odom_tf = self.buffer.lookup_transform('odom', 'base_footprint', Time())
        except Exception:  # noqa: BLE001 -- not yet
            return
        odom = planar(odom_tf)
        stamp = odom_tf.header.stamp.sec + 1e-9 * odom_tf.header.stamp.nanosec
        if self.rows and abs(stamp - self.rows[-1][0]) < 1e-6:
            return
        try:
            corr = planar(self.buffer.lookup_transform('map', 'odom', Time()))
        except Exception:  # noqa: BLE001 -- slam_toolbox has not published map -> odom yet
            corr = None
        slam = compose(corr, odom) if corr else None
        self.rows.append((stamp, *odom, *(slam or (math.nan,) * 3), *(corr or (math.nan,) * 3)))

    def save(self, out):
        os.makedirs(out, exist_ok=True)
        cols = ['stamp', 'odom_x', 'odom_y', 'odom_yaw', 'slam_x', 'slam_y', 'slam_yaw', 'corr_x', 'corr_y', 'corr_yaw']
        with open(os.path.join(out, 'trajectory.csv'), 'w', newline='') as f:
            w = csv.writer(f); w.writerow(cols); w.writerows(self.rows)
        t = np.array(self.rows, dtype=float) if self.rows else np.zeros((0, len(cols)))
        summary = dict(scans_received=self.scans, graph_vertices=self.vertices, samples=len(t))
        if len(t):
            odom_path = float(np.sum(np.hypot(np.diff(t[:, 1]), np.diff(t[:, 2]))))
            turned = float(np.sum(np.abs([wrap(a) for a in np.diff(t[:, 3])])))
            have = np.isfinite(t[:, 4])
            summary.update(duration_s=round(float(t[-1, 0] - t[0, 0]), 1), odom_path_m=round(odom_path, 3),
                           odom_turned_deg=round(math.degrees(turned), 1),
                           odom_final=[round(v, 3) for v in t[-1, 1:3]] + [round(math.degrees(t[-1, 3]), 1)])
            if have.any():
                s = t[have]
                # map -> odom relative to its first value: what SLAM changed about the odometry
                c0 = s[0, 7:10]
                dpos = np.hypot(s[:, 7] - c0[0], s[:, 8] - c0[1])
                dyaw = np.degrees(np.abs([wrap(a - c0[2]) for a in s[:, 9]]))
                summary.update(
                    slam_final=[round(v, 3) for v in s[-1, 4:6]] + [round(math.degrees(s[-1, 6]), 1)],
                    correction_final=dict(pos_m=round(float(dpos[-1]), 3), yaw_deg=round(float(dyaw[-1]), 2)),
                    correction_max=dict(pos_m=round(float(dpos.max()), 3), yaw_deg=round(float(dyaw.max()), 2)))
        if self.map is not None:
            m = self.map
            grid = np.asarray(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
            np.save(os.path.join(out, 'map.npy'), grid)
            info = dict(resolution=m.info.resolution, width=m.info.width, height=m.info.height,
                        origin=[m.info.origin.position.x, m.info.origin.position.y])
            json.dump(info, open(os.path.join(out, 'map_info.json'), 'w'))
            summary['map'] = dict(size_m=[round(m.info.width * m.info.resolution, 2), round(m.info.height * m.info.resolution, 2)],
                                  occupied_cells=int((grid >= 65).sum()), free_cells=int((grid == 0).sum()),
                                  unknown_cells=int((grid < 0).sum()))
            self.plot(out, grid, info, t)
        json.dump(summary, open(os.path.join(out, 'summary.json'), 'w'), indent=1)
        print(json.dumps(summary, indent=1))

    def plot(self, out, grid, info, t):
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        img = np.full(grid.shape, 0.80)               # unknown: light gray
        img[grid == 0] = 1.0                           # free: white
        img[grid >= 65] = 0.0                          # occupied: black
        mid = (grid > 0) & (grid < 65)
        img[mid] = 1.0 - grid[mid] / 100.0
        r, (ox, oy) = info['resolution'], info['origin']
        extent = [ox, ox + info['width'] * r, oy, oy + info['height'] * r]
        fig, ax = plt.subplots(figsize=(7, 7))
        ax.imshow(img, cmap='gray', vmin=0, vmax=1, origin='lower', extent=extent, interpolation='nearest')
        if len(t):
            ax.plot(t[:, 1], t[:, 2], '--', color='#eb6834', lw=2, label='odometry (odom frame)')
            have = np.isfinite(t[:, 4])
            if have.any():
                ax.plot(t[have, 4], t[have, 5], '-', color='#2a78d6', lw=2, label='SLAM (map frame)')
            ax.plot(t[0, 1], t[0, 2], 'o', color='#0b0b0b', ms=6, label='start')
        ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)'); ax.set_aspect('equal')
        ax.set_title(f'{os.path.basename(out.rstrip("/"))}: slam_toolbox map\n'
                     'black occupied, white free, gray unknown')
        ax.legend(loc='upper right', fontsize=8)
        fig.savefig(os.path.join(out, 'map.png'), dpi=100, bbox_inches='tight')


def main():
    out = sys.argv[1]
    rclpy.init()
    node = Recorder()
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    while not stop.is_set():
        rclpy.spin_once(node, timeout_sec=0.1)
    node.save(out)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
