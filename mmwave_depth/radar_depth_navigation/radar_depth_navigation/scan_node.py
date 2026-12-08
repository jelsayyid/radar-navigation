"""ROS 2 node: learned depth -> sensor_msgs/LaserScan for 2D SLAM (slam_toolbox, Cartographer).

Subscribes to radar/depth/points (radar_depth's organized cloud in radar_link, stamped at the
radar frame's capture time) and publishes radar/depth/scan with the same frame and stamp. There is
one beam per depth-map column (128 over +-50 degrees). Each beam's range is the horizontal
distance to the column's nearest obstacle under depth_obstacles' own filter and thresholds
(scan.py), so the scan and the occupancy grid see the same obstacles. Ranges are +inf where a
column saw no obstacle and NaN where it saw nothing usable (REP 117).

The beam layout comes from the model bundle's model.json grid, the same source radar_depth's
rays use, so recordings without radar/depth/info (published once at start) work too.

A LaserScan is planar, so radar_link must be level; the measured mount is. The node warns if the
mount transform tilts radar_link by more than 2 degrees.

Also publishes radar/depth/scan_status (std_msgs/String JSON, once per second): scans per second,
and the average beams with an obstacle, free (+inf) and unknown (NaN), and processing time.

Runs in the system Python: it needs no model packages.
"""
import json
import math
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from .bundle import bundle_path, read_json
from .obstacle_node import cloud_xyz
from .obstacles import FOOTPRINT, classify, mark_near, rotation_matrix, to_base
from .scan import beam_angles, beam_counts, column_ranges

MAX_TILT_DEG = 2.0


class DepthScan(Node):
    def __init__(self):
        super().__init__('depth_scan')
        # Filter defaults are obstacles.launch.py's, so a bare `ros2 run` matches the grid.
        p = {name: self.declare_parameter(name, default).value for name, default in dict(
            input_topic='radar/depth/points', output_topic='radar/depth/scan',
            base_frame='base_footprint', bundle='~/mmwave_depth/radar0_default_18h_32835901_step264329',
            min_height=0.15, max_height=1.0, max_range=8.0, min_depth=0.45, range_offset=0.15,
            footprint=list(FOOTPRINT), footprint_margin=0.05, range_min=0.05).items()}
        if len(p['footprint']) != 4:
            raise ValueError('footprint must be [x_min, x_max, y_min, y_max]')
        if not p['min_height'] < p['max_height']:
            raise ValueError('min_height must be below max_height')
        grid = read_json(bundle_path(p['bundle']), 'model.json')['grid']
        self.angle_min, self.angle_step, self.beams = beam_angles(
            grid['az_min_rad'], grid['az_max_rad'], grid['n_az'])
        self.n_el = int(grid['n_el'])
        self.p = p
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pub = self.create_publisher(LaserScan, p['output_topic'], 5)
        self.status_pub = self.create_publisher(String, 'radar/depth/scan_status', 10)
        self.create_subscription(PointCloud2, p['input_topic'], self.receive, 5)
        self.tilt_checked = False
        self.last_stamp = None
        self.scans = 0
        self.beam_totals = dict(obstacle=0, free=0, unknown=0)
        self.busy_s = 0.0
        self.last_report = (time.monotonic(), 0, dict(self.beam_totals), 0.0)
        self.create_timer(1.0, self.report)
        self.get_logger().info(
            f'scan: {self.beams} beams, {math.degrees(self.angle_min):+.1f} to '
            f'{math.degrees(self.angle_min + (self.beams - 1) * self.angle_step):+.1f} deg; obstacles '
            f'{p["min_height"]:.2f}-{p["max_height"]:.2f} m above the floor, {p["min_depth"]:.2f}-'
            f'{p["max_range"]:.1f} m from the radar, ranges moved {p["range_offset"]:+.2f} m; '
            f'{p["input_topic"]} -> {p["output_topic"]}')

    def receive(self, msg):
        started = time.perf_counter()
        if msg.height != self.n_el or msg.width != self.beams:
            self.get_logger().error(
                f'cloud is {msg.height} x {msg.width}, the model grid is {self.n_el} x {self.beams}: '
                'expected radar_depth\'s organized cloud from the same bundle', throttle_duration_sec=5.0)
            return
        try:
            tf = self.buffer.lookup_transform(self.p['base_frame'], msg.header.frame_id, Time())
        except Exception as e:  # noqa: BLE001 -- tf2 raises several types; all mean "not yet"
            self.get_logger().warning(f'waiting for the radar mount transform: {e}', throttle_duration_sec=5.0)
            return
        t, q = tf.transform.translation, tf.transform.rotation
        rotation = rotation_matrix(q.x, q.y, q.z, q.w)
        if not self.tilt_checked:
            self.tilt_checked = True
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, rotation[2, 2]))))
            if tilt > MAX_TILT_DEG:
                self.get_logger().warning(f'{msg.header.frame_id} is tilted {tilt:.1f} deg from level; '
                                          'a planar scan in it misplaces obstacles')
        try:
            points = cloud_xyz(msg)
        except ValueError as e:
            self.get_logger().error(f'cloud rejected: {e}', throttle_duration_sec=5.0)
            return
        flat = points.reshape(-1, 3)
        base = to_base(flat, rotation, (t.x, t.y, t.z))
        label = classify(base, (t.x, t.y), self.p['min_height'], self.p['max_height'],
                         self.p['max_range'], tuple(self.p['footprint']), self.p['footprint_margin'])
        mark_near(label, flat, self.p['min_depth'])
        ranges = column_ranges(points, label.reshape(points.shape[:2]), self.p['range_offset'])

        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        period = stamp - self.last_stamp if self.last_stamp is not None else 0.0
        self.last_stamp = stamp
        scan = LaserScan(header=msg.header, angle_min=self.angle_min,
                         angle_max=self.angle_min + (self.beams - 1) * self.angle_step,
                         angle_increment=self.angle_step, time_increment=0.0,  # one depth frame: all beams at once
                         scan_time=period if 0.0 < period < 2.0 else 0.0,
                         range_min=self.p['range_min'],
                         range_max=self.p['max_range'] + max(0.0, self.p['range_offset']))
        scan.ranges = ranges.tolist()
        self.pub.publish(scan)
        for key, n in beam_counts(ranges).items():
            self.beam_totals[key] += n
        self.scans += 1
        self.busy_s += time.perf_counter() - started

    def report(self):
        now = time.monotonic()
        then, scans, totals, busy = self.last_report
        self.last_report = (now, self.scans, dict(self.beam_totals), self.busy_s)
        new = self.scans - scans
        status = dict(scans_hz=round(new / max(now - then, 1e-6), 2), scans=self.scans, beams=self.beams,
                      per_scan=({k: round((self.beam_totals[k] - totals[k]) / new, 1) for k in totals}
                                if new else None),
                      processing_ms=round(1e3 * (self.busy_s - busy) / new, 1) if new else None)
        self.status_pub.publish(String(data=json.dumps(status)))


def main():
    # Same signal handling as depth_obstacles (radar_navigation's lifecycle helpers).
    from radar_navigation.lifecycle import begin_cleanup, initialize
    requested = initialize()
    try:
        node = DepthScan()
    except (ValueError, OSError, KeyError) as e:
        rclpy.logging.get_logger('depth_scan').fatal(str(e))
        rclpy.try_shutdown()
        raise SystemExit(1)
    try:
        while rclpy.ok() and not requested.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
    except ExternalShutdownException:
        pass
    finally:
        begin_cleanup()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
