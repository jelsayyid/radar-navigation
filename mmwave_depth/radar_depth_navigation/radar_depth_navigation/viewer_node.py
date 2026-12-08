"""ROS 2 node: browser viewer for the learned depth, its floor filter and the occupancy grid.

Serves http://localhost:PORT (parameter port, default 8765). The page is the model bundle's
depth viewer extended (web/viewer.html):
  - the depth image and top-down view, from radar/depth/image and radar/depth/info;
  - the top-down points coloured by depth_obstacles' decision for each ray
    (radar/depth/obstacle_labels): obstacle kept, floor removed, or ignored;
  - the occupancy grid radar_node builds from the obstacles (/radar_front/occupancy), drawn
    around the radar on the same scale as the top-down view.
It only subscribes, so it also shows recordings (ros2 bag play). Without depth_obstacles or
radar_node running it shows the depth alone. Runs in the system Python.
"""
import json
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from .obstacles import FOOTPRINT, REASONS
from .viewer_server import LiveStore, serve


def stamp_ns(header):
    return header.stamp.sec * 10**9 + header.stamp.nanosec


def planar(tf):
    """TransformStamped -> (x, y, yaw)."""
    t, q = tf.transform.translation, tf.transform.rotation
    return (t.x, t.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


class DepthViewer(Node):
    def __init__(self):
        super().__init__('depth_viewer')
        p = {name: self.declare_parameter(name, default).value for name, default in dict(
            port=8765, host='127.0.0.1', base_frame='base_footprint',
            depth_topic='radar/depth/image', info_topic='radar/depth/info',
            labels_topic='radar/depth/obstacle_labels', status_topic='radar/depth/obstacle_status',
            grid_topic='/radar_front/occupancy').items()}
        self.p = p
        self.store = LiveStore()
        self.depth_info = None
        self.filter = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, p['info_topic'], self.on_info, latched)
        self.create_subscription(Image, p['depth_topic'], self.on_depth, 5)
        self.create_subscription(Image, p['labels_topic'], self.on_labels, 5)
        self.create_subscription(String, p['status_topic'], self.on_status, 5)
        self.create_subscription(OccupancyGrid, p['grid_topic'], self.on_grid, latched)
        self.create_timer(0.1, lambda: self.store.expire(time.monotonic()))
        page = (Path(get_package_share_directory('radar_depth_navigation')) / 'web' / 'viewer.html').read_bytes()
        self.server = serve(self.store, page, p['host'], p['port'])
        shown = 'localhost' if p['host'] in ('127.0.0.1', '0.0.0.0') else p['host']
        self.get_logger().info(f'viewer at http://{shown}:{p["port"]} (VS Code forwards the port: PORTS tab)')

    def radar_frame(self):
        return (self.depth_info or {}).get('frame_id', 'radar_link')

    def on_info(self, msg):
        i = json.loads(msg.data)
        self.depth_info = i
        self.store.set_info(dict(
            mode='live', title='Live from the radar', model=f'{i.get("run", "?")} ({i.get("checkpoint", "?")})',
            n_el=len(i['elevation_rad']), n_az=len(i['azimuth_rad']),
            azimuth_deg=[round(math.degrees(a), 4) for a in i['azimuth_rad']],
            elevation_deg=[round(math.degrees(e), 4) for e in i['elevation_rad']],
            range_bin_m=i['range_bin_m'], max_range_m=i['max_range_m'],
            footprint=list(FOOTPRINT), labels=list(REASONS), base_frame=self.p['base_frame']))

    def on_depth(self, msg):
        if msg.encoding != '32FC1':
            self.get_logger().warning(f'depth image encoding {msg.encoding}, expected 32FC1',
                                      throttle_duration_sec=10.0)
            return
        rows = np.frombuffer(msg.data, dtype='>f4' if msg.is_bigendian else '<f4')
        depth = rows.reshape(msg.height, msg.step // 4)[:, :msg.width]
        self.store.add_depth(stamp_ns(msg.header), depth, time.monotonic())

    def on_labels(self, msg):
        if msg.encoding != 'mono8':
            return
        labels = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width]
        self.store.add_labels(stamp_ns(msg.header), labels, self.filter, time.monotonic())

    def on_status(self, msg):
        s = json.loads(msg.data)
        if all(k in s for k in ('min_height', 'max_height', 'max_range')):
            self.filter = (f'{s["min_height"]:.2f} {s["max_height"]:.2f} {s["max_range"]:.1f} '
                           f'{s.get("min_depth", 0.0):.2f}')

    def on_grid(self, msg):
        radar = mount = None
        try:
            radar = planar(self.buffer.lookup_transform(msg.header.frame_id, self.radar_frame(), Time()))
            mount = planar(self.buffer.lookup_transform(self.p['base_frame'], self.radar_frame(), Time()))
        except Exception as e:  # noqa: BLE001 -- tf2 raises several types; all mean "not yet"
            self.get_logger().warning(f'waiting for transforms to draw the grid: {e}', throttle_duration_sec=10.0)
        o = msg.info.origin.position
        self.store.set_grid(msg.info.width, msg.info.height, msg.info.resolution, (o.x, o.y),
                            msg.header.frame_id, np.asarray(msg.data, dtype=np.int8), radar, mount,
                            time.monotonic())


def main():
    from radar_navigation.lifecycle import begin_cleanup, initialize
    requested = initialize()
    try:
        node = DepthViewer()
    except OSError as e:
        rclpy.logging.get_logger('depth_viewer').fatal(
            f'cannot serve the viewer ({e}); is another viewer or live_depth.py --view using the port?')
        rclpy.try_shutdown()
        raise SystemExit(1)
    try:
        while rclpy.ok() and not requested.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
    except ExternalShutdownException:
        pass
    finally:
        begin_cleanup()
        node.server.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
