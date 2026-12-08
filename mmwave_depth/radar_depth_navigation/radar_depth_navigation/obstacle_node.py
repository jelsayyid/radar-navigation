"""ROS 2 node: learned-depth points -> obstacle points for radar_navigation's occupancy pipeline.

Subscribes to radar/depth/points (radar_depth's organized cloud in radar_link). Each point is
moved into base_footprint with the radar mount transform. The node then drops the floor (below
min_height), overhead returns (above max_height), returns farther than max_range, returns
inside the robot's outline, and would-be obstacles within min_depth of the radar: while the robot
moves the model returns many false ones there (PROGRESS.md, 2026-11-16). It keeps one point per
voxel (5 cm cubes by default, finer than radar_node's 0.1 m grid cells) and publishes them on
radar/depth/obstacles: x, y, z, doppler
float32 in the input frame (radar_link), with the input's stamp. doppler is always 0, because
the depth model measures no velocity. This is the cloud radar_navigation's radar_node takes as
its input_topic, in place of the radar's on-chip point cloud.

Also publishes radar/depth/obstacle_labels (sensor_msgs/Image mono8, the input cloud's shape and
stamp: each ray's decision as an index into obstacles.REASONS, 0 = kept as an obstacle) for the
viewer, and radar/depth/obstacle_status (std_msgs/String JSON, once per second): clouds per
second, obstacle and published points, the share of points per decision, and the thresholds.

Runs in the system Python: it needs no model packages.
"""
import array
import json
import sys
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from .obstacles import (FOOTPRINT, REASONS, classify, counts, mark_near, one_per_voxel, push_out,
                        rotation_matrix, to_base)

FIELDS = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
          for i, name in enumerate(('x', 'y', 'z', 'doppler'))]


def cloud_xyz(msg):
    """PointCloud2 with float32 x, y, z fields -> (height, width, 3) float32 array."""
    fields = {f.name: f for f in msg.fields}
    for name in 'xyz':
        f = fields.get(name)
        if f is None or f.datatype != PointField.FLOAT32 or f.count != 1:
            raise ValueError(f'expected a float32 field {name}')
    endian = '>' if msg.is_bigendian else '<'
    dtype = np.dtype({'names': list('xyz'), 'formats': [endian + 'f4'] * 3,
                      'offsets': [fields[n].offset for n in 'xyz'], 'itemsize': msg.point_step})
    raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.row_step)
    cells = np.ascontiguousarray(raw[:, :msg.width * msg.point_step]).view(dtype)
    return np.stack([cells['x'], cells['y'], cells['z']], axis=-1).astype(np.float32)


class DepthObstacles(Node):
    def __init__(self):
        super().__init__('depth_obstacles')
        p = {name: self.declare_parameter(name, default).value for name, default in dict(
            input_topic='radar/depth/points', output_topic='radar/depth/obstacles',
            base_frame='base_footprint', min_height=0.15, max_height=1.0, max_range=8.0, min_depth=0.45,
            footprint=list(FOOTPRINT), footprint_margin=0.05, voxel=0.05, range_offset=0.0).items()}
        if len(p['footprint']) != 4:
            raise ValueError('footprint must be [x_min, x_max, y_min, y_max]')
        if not p['min_height'] < p['max_height']:
            raise ValueError('min_height must be below max_height')
        self.p = p
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pub = self.create_publisher(PointCloud2, p['output_topic'], 5)
        self.labels_pub = self.create_publisher(Image, 'radar/depth/obstacle_labels', 5)
        self.status_pub = self.create_publisher(String, 'radar/depth/obstacle_status', 10)
        self.create_subscription(PointCloud2, p['input_topic'], self.receive, 5)
        self.reasons = dict.fromkeys(REASONS, 0)
        self.clouds = self.published = 0
        self.busy_s = 0.0
        self.last_report = (time.monotonic(), 0, dict(self.reasons), 0.0, 0)
        self.create_timer(1.0, self.report)
        self.get_logger().info(
            f'obstacles: {p["min_height"]:.2f}-{p["max_height"]:.2f} m above the floor, '
            f'{p["min_depth"]:.2f}-{p["max_range"]:.1f} m from the radar, outside the robot; '
            f'{p["input_topic"]} -> {p["output_topic"]}; published obstacles moved {p["range_offset"]:+.2f} m '
            f'along their rays (model range calibration)')

    def receive(self, msg):
        started = time.perf_counter()
        try:
            tf = self.buffer.lookup_transform(self.p['base_frame'], msg.header.frame_id, Time())
        except Exception as e:  # noqa: BLE001 -- tf2 raises several types; all mean "not yet"
            self.get_logger().warning(f'waiting for the radar mount transform: {e}', throttle_duration_sec=5.0)
            return
        t, q = tf.transform.translation, tf.transform.rotation
        try:
            points = cloud_xyz(msg).reshape(-1, 3)
        except ValueError as e:
            self.get_logger().error(f'cloud rejected: {e}', throttle_duration_sec=5.0)
            return
        base = to_base(points, rotation_matrix(q.x, q.y, q.z, q.w), (t.x, t.y, t.z))
        label = classify(base, (t.x, t.y), self.p['min_height'], self.p['max_height'],
                         self.p['max_range'], tuple(self.p['footprint']), self.p['footprint_margin'])
        mark_near(label, points, self.p['min_depth'])
        obstacle = np.flatnonzero(label == 0)
        obstacle = obstacle[one_per_voxel(base[obstacle], self.p['voxel'])]
        kept = np.zeros((len(obstacle), 4), dtype=np.float32)
        # Filter decisions use the model's own distances; the published points are calibrated.
        kept[:, :3] = push_out(points[obstacle], self.p['range_offset'])
        out = PointCloud2(header=msg.header, height=1, width=len(kept), fields=FIELDS,
                          is_bigendian=sys.byteorder == 'big', point_step=16,
                          row_step=16 * len(kept), is_dense=True)
        out.data = array.array('B', kept.tobytes())
        self.pub.publish(out)
        image = Image(header=msg.header, height=msg.height, width=msg.width, encoding='mono8',
                      is_bigendian=0, step=msg.width)
        image.data = array.array('B', label.astype(np.uint8).tobytes())
        self.labels_pub.publish(image)
        for reason, n in counts(label).items():
            self.reasons[reason] += n
        self.clouds += 1
        self.published += len(kept)
        self.busy_s += time.perf_counter() - started

    def report(self):
        now = time.monotonic()
        then, clouds, reasons, busy, published = self.last_report
        self.last_report = (now, self.clouds, dict(self.reasons), self.busy_s, self.published)
        new = self.clouds - clouds
        delta = {k: self.reasons[k] - reasons[k] for k in REASONS}
        total = sum(delta.values())
        status = dict(clouds_hz=round(new / max(now - then, 1e-6), 2), clouds=self.clouds,
                      obstacle_points_per_cloud=round(delta['kept'] / new, 1) if new else None,
                      published_per_cloud=round((self.published - published) / new, 1) if new else None,
                      share=({k: round(v / total, 4) for k, v in delta.items()} if total else None),
                      processing_ms=round(1e3 * (self.busy_s - busy) / new, 1) if new else None,
                      min_height=self.p['min_height'], max_height=self.p['max_height'],
                      max_range=self.p['max_range'], min_depth=self.p['min_depth'],
                      range_offset=self.p['range_offset'])
        self.status_pub.publish(String(data=json.dumps(status)))


def main():
    # Ctrl+C reaches every node twice (terminal and launch); these handlers only set a flag,
    # and cleanup ignores further signals, as in radar_navigation's own nodes.
    from radar_navigation.lifecycle import begin_cleanup, initialize
    requested = initialize()
    try:
        node = DepthObstacles()
    except ValueError as e:
        rclpy.logging.get_logger('depth_obstacles').fatal(str(e))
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
