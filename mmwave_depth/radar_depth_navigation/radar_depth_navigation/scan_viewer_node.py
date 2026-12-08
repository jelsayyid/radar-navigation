"""ROS 2 node: a light live browser viewer for radar/depth/scan (depth_scan's LaserScan).

Serves http://localhost:PORT (parameter port, default 8766; the depth viewer uses 8765). The page
(web/scan_viewer.html) draws the newest scan top-down around the robot: each beam's nearest
obstacle, the free space it saw, unknown beams, the nearest obstacle, with a hover readout per
beam and a table view. It only subscribes, so it also shows recordings (ros2 bag play).

API: GET / (the page) and GET /api/scan?after=SEQ: the newest scan as JSON, or 204 when nothing
newer than SEQ has arrived. Per beam it sends a range (m, null when there is none) and a state
letter: o = obstacle, f = free (+inf: seen, no obstacle within range_max), u = unknown (NaN).

Runs in the system Python. Light: one subscriber, no numpy work beyond the 128 beams.
"""
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from .obstacles import FOOTPRINT
from .scan import beam_states
from .viewer_server import _Rate


class ScanStore:
    """Thread-safe newest scan, as encoded JSON."""

    def __init__(self):
        self.lock = threading.Lock()
        self.seq = 0
        self.body = None
        self.boot = round(time.time(), 3)     # lets the page notice a restarted viewer (seq starts over)

    def put(self, scan):
        with self.lock:
            self.seq += 1
            scan['seq'] = self.seq
            scan['boot'] = self.boot
            self.body = json.dumps(scan, separators=(',', ':')).encode()

    def newer_than(self, after):
        with self.lock:
            return self.body if self.body is not None and self.seq > after else None


def serve(store, page, host, port):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            url = urlparse(self.path)
            if url.path in ('/', '/index.html'):
                return self.reply(200, page, 'text/html; charset=utf-8')
            if url.path == '/api/scan':
                try:
                    after = int(parse_qs(url.query).get('after', ['0'])[0])
                except ValueError:
                    after = 0
                body = store.newer_than(after)
                return self.reply(200, body, 'application/json') if body else self.reply(204, b'', None)
            self.reply(404, b'not found', 'text/plain')

        def reply(self, code, body, kind):
            self.send_response(code)
            if kind:
                self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    server = ThreadingHTTPServer((host, port), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


class ScanViewer(Node):
    def __init__(self):
        super().__init__('scan_viewer')
        p = {name: self.declare_parameter(name, default).value for name, default in dict(
            port=8766, host='127.0.0.1', scan_topic='radar/depth/scan', base_frame='base_footprint').items()}
        self.p = p
        self.store = ScanStore()
        self.rate = _Rate()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(LaserScan, p['scan_topic'], self.on_scan, 5)
        page = (Path(get_package_share_directory('radar_depth_navigation')) / 'web' / 'scan_viewer.html').read_bytes()
        self.server = serve(self.store, page, p['host'], p['port'])
        shown = 'localhost' if p['host'] in ('127.0.0.1', '0.0.0.0') else p['host']
        self.get_logger().info(f'scan viewer at http://{shown}:{p["port"]} for {p["scan_topic"]} '
                               '(VS Code forwards the port: PORTS tab)')

    def mount(self, frame):
        """Scan frame's (x, y, yaw) in base_frame, or None until the transform is known."""
        try:
            tf = self.buffer.lookup_transform(self.p['base_frame'], frame, Time())
        except Exception:  # noqa: BLE001 -- tf2 raises several types; all mean "not yet"
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return dict(x=round(t.x, 4), y=round(t.y, 4), yaw=round(yaw, 5))

    def on_scan(self, msg):
        now = time.monotonic()
        self.rate.tick(now)
        ranges, states, counts, nearest = beam_states(list(msg.ranges))
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp
        self.store.put(dict(
            frame=msg.header.frame_id, stamp=round(stamp, 3), base_frame=self.p['base_frame'],
            angle_min=msg.angle_min, angle_increment=msg.angle_increment,
            range_min=msg.range_min, range_max=msg.range_max, ranges=ranges, states=states,
            counts=counts, nearest=nearest, rate_hz=round(self.rate.value, 2) if self.rate.value else None,
            age_s=round(age, 3), mount=self.mount(msg.header.frame_id), footprint=list(FOOTPRINT)))


def main():
    from radar_navigation.lifecycle import begin_cleanup, initialize
    requested = initialize()
    try:
        node = ScanViewer()
    except OSError as e:
        rclpy.logging.get_logger('scan_viewer').fatal(
            f'cannot serve the scan viewer ({e}); is another viewer using the port? Set port:=...')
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
