"""Browser viewer for radar_iq_driver: the range-azimuth heatmap with the radar points on top.

Only subscribes (radar/range_azimuth, radar/points, radar/dca_info, radar/dca_status); it never
opens the radar, so it runs alongside the driver, on the Jetson or any machine on the same
ROS domain.

    ros2 run radar_iq_ros radar_iq_viewer             # then open http://localhost:8765
    ros2 run radar_iq_ros radar_iq_viewer --ros-args -p port:=8766 -p host:=0.0.0.0

From a laptop: VS Code Remote-SSH forwards the port by itself (PORTS tab); from plain ssh,
connect with  ssh -L 8765:localhost:8765 <user>@<jetson>.  host:=0.0.0.0 serves the page to the
whole network instead (no login: anyone who can reach the port sees the radar).

The browser gets each range-azimuth map as bytes in 0.5 dB steps from 10 dB under the frame's
median (its noise floor, roughly) up, and draws the top view itself.
"""
import base64
import json
import queue
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import String

PAGE = Path(__file__).resolve().parent / 'viewer_page.html'
DB_STEP, DB_BELOW_MEDIAN = 0.5, 10.0


class Hub:
    """Fan-out of server-sent events to every open page. A slow page loses events, not memory."""

    def __init__(self):
        self.lock = threading.Lock()
        self.clients = set()
        self.sticky = {}                  # last info/status, sent first to a newly opened page

    def publish(self, kind, payload, sticky=False):
        event = f'event: {kind}\ndata: {json.dumps(payload, separators=(",", ":"))}\n\n'.encode()
        with self.lock:
            if sticky:
                self.sticky[kind] = event
            for q in self.clients:
                try:
                    q.put_nowait(event)
                except queue.Full:
                    pass

    def subscribe(self):
        q = queue.Queue(maxsize=20)
        with self.lock:
            for event in self.sticky.values():
                q.put_nowait(event)
            self.clients.add(q)
        return q

    def unsubscribe(self, q):
        with self.lock:
            self.clients.discard(q)


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path in ('/', '/index.html'):
            body = PAGE.read_bytes()
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-cache')
            self.end_headers()
            self.wfile.write(body)
        elif self.path == '/stream':
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-cache')
            self.end_headers()
            q = self.server.hub.subscribe()
            try:
                while True:
                    try:
                        self.wfile.write(q.get(timeout=1.0))
                    except queue.Empty:
                        self.wfile.write(b': keepalive\n\n')     # also notices closed pages
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError):
                pass
            finally:
                self.server.hub.unsubscribe(q)
        else:
            self.send_error(404)

    def log_message(self, *args):
        pass


def stamp_key(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


class RadarViewer(Node):
    def __init__(self, hub):
        super().__init__('radar_iq_viewer')
        self.host = self.declare_parameter('host', '127.0.0.1').value
        self.port = self.declare_parameter('port', 8765).value
        self.hub = hub
        self.min_range = 0.0
        self.ranges = None
        self.points = {}                  # stamp -> points not yet matched with their map
        self.last_map = None              # stamp of the last map sent
        self.create_subscription(Image, 'radar/range_azimuth', self.on_map, 2)
        self.create_subscription(PointCloud2, 'radar/points', self.on_points, 2)
        self.create_subscription(String, 'radar/dca_status', self.on_status, 5)
        self.create_subscription(String, 'radar/dca_info', self.on_info,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_info(self, msg):
        info = json.loads(msg.data)
        self.ranges = np.asarray(info['range_azimuth_rows_m'])
        self.min_range = float(info.get('min_range', 0.0))
        keep = ('range_azimuth_rows_m', 'range_azimuth_columns_sin_angle', 'range_bin_m',
                'velocity_bin_m_s', 'angle_sign', 'min_range', 'fov_deg', 'dynamic_range_db',
                'points', 'unverified', 'frame_period_ms', 'cfg_file', 'fpga_version')
        self.hub.publish('info', {k: info[k] for k in keep if k in info}, sticky=True)

    def on_status(self, msg):
        self.hub.publish('status', json.loads(msg.data), sticky=True)

    def on_points(self, msg):
        names = [f.name for f in msg.fields]
        dtype = np.dtype({'names': names, 'formats': ['<f4'] * len(names),
                          'offsets': [f.offset for f in msg.fields], 'itemsize': msg.point_step})
        cloud = np.frombuffer(bytes(msg.data), dtype, count=msg.width * msg.height)
        cols = [cloud[n] if n in names else np.zeros(len(cloud), np.float32)
                for n in ('x', 'y', 'velocity', 'snr')]
        points = np.round(np.stack(cols, axis=1).astype(float), 3).tolist() if len(cloud) else []
        key = stamp_key(msg.header)
        if key == self.last_map:          # its map went out already
            self.hub.publish('points', dict(stamp=key, points=points))
        else:
            self.points[key] = points
            for old in sorted(self.points)[:-5]:
                del self.points[old]

    def on_map(self, msg):
        ra = np.frombuffer(bytes(msg.data), np.float32).reshape(msg.height, msg.width)
        rows = ra[self.ranges >= self.min_range] if self.ranges is not None and len(self.ranges) == len(ra) else ra
        median = float(np.median(rows))
        base = median - DB_BELOW_MEDIAN
        levels = np.clip(np.rint((ra - base) / DB_STEP), 0, 255).astype(np.uint8)
        key = stamp_key(msg.header)
        self.last_map = key
        self.hub.publish('frame', dict(
            stamp=key, rows=int(msg.height), cols=int(msg.width), median_db=round(median, 2),
            base_db=round(base, 2), step_db=DB_STEP,
            map=base64.b64encode(levels.tobytes()).decode(), points=self.points.pop(key, None)))


def main():
    rclpy.init()
    hub = Hub()
    node = RadarViewer(hub)
    try:
        server = ThreadingHTTPServer((node.host, node.port), Handler)
    except OSError as e:
        node.get_logger().fatal(f'cannot serve on {node.host}:{node.port}: {e} '
                                '(is another viewer running? pass -p port:=...)')
        node.destroy_node()
        rclpy.try_shutdown()
        raise SystemExit(1)
    server.daemon_threads = True
    server.hub = hub
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f'radar viewer at http://localhost:{node.port}  (serving on {node.host}; '
                           'subscribes only, never opens the radar)')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        server.shutdown()
        server.server_close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
