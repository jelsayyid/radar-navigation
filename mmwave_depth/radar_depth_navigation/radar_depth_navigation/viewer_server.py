"""Browser viewer data and web server: the newest depth map with the filter's decision for each
ray, and the newest occupancy grid. No ROS imports; viewer_node.py feeds it from topics.

The page (web/viewer.html) is a copy of the model bundle's depth_viewer.html with the filter
colours and the occupancy grid added. Its API: /api/info (JSON), /api/frame?after=N (float32
depths, then one uint8 label per ray when the filter runs), /api/grid?after=N (int8 cells).
"""
import json
import math
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import numpy as np

LABEL_WAIT_S = 0.5      # a depth map waits this long for its filter labels
LABELS_RECENT_S = 2.0   # labels seen within this time: the filter runs, so wait for them


class _Rate:
    """Smoothed arrivals per second, like the bundle viewer's."""

    def __init__(self):
        self.last = self.value = None

    def tick(self, now):
        if self.last is not None and now > self.last:
            inst = 1.0 / (now - self.last)
            self.value = inst if self.value is None else 0.8 * self.value + 0.2 * inst
        self.last = now


class LiveStore:
    """Thread-safe newest frame and grid. `now` is a monotonic clock in seconds."""

    def __init__(self):
        self.lock = threading.Lock()
        self.info = None
        self.frame = None            # dict: index, stamp_ns, t, depth, labels, filter
        self.count = 0
        self.t0 = None
        self.rate = _Rate()
        self.pending = {}            # stamp_ns -> (depth, received)
        self.labels = {}             # stamp_ns -> (labels, filter)
        self.last_labels = -math.inf
        self.grid = None
        self.grid_count = 0
        self.grid_rate = _Rate()

    def set_info(self, info):
        with self.lock:
            self.info = info

    def add_depth(self, stamp_ns, depth, now):
        with self.lock:
            got = self.labels.pop(stamp_ns, None)
            if got is not None:
                self._emit(stamp_ns, depth, *got, now)
            elif now - self.last_labels > LABELS_RECENT_S:
                self._emit(stamp_ns, depth, None, None, now)     # no filter running
            else:
                self.pending[stamp_ns] = (depth, now)

    def add_labels(self, stamp_ns, labels, filt, now):
        with self.lock:
            self.last_labels = now
            got = self.pending.pop(stamp_ns, None)
            if got is not None:
                self._emit(stamp_ns, got[0], labels, filt, now)
            elif self.frame is None or stamp_ns > self.frame['stamp_ns']:
                self.labels[stamp_ns] = (labels, filt)
                for old in sorted(self.labels)[:-20]:
                    del self.labels[old]

    def expire(self, now):
        """Show depth maps whose labels did not arrive in time, without labels."""
        with self.lock:
            for stamp in sorted(self.pending):
                depth, got = self.pending[stamp]
                if now - got >= LABEL_WAIT_S:
                    del self.pending[stamp]
                    self._emit(stamp, depth, None, None, now)

    def _emit(self, stamp_ns, depth, labels, filt, now):
        if self.frame is not None and stamp_ns <= self.frame['stamp_ns']:
            return                                                # never step back in time
        if self.t0 is None:
            self.t0 = stamp_ns
        self.rate.tick(now)
        self.frame = dict(index=self.count, stamp_ns=stamp_ns, t=(stamp_ns - self.t0) / 1e9,
                          depth=np.asarray(depth, dtype='<f4').tobytes(),
                          labels=None if labels is None else np.asarray(labels, dtype=np.uint8).tobytes(),
                          filter=filt)
        self.count += 1
        for old in [s for s in self.pending if s < stamp_ns]:
            del self.pending[old]
        for old in [s for s in self.labels if s <= stamp_ns]:
            del self.labels[old]

    def set_grid(self, width, height, resolution, origin, frame_id, cells, radar, mount, now):
        """radar: (x, y, yaw) of the radar in the grid's frame; mount: the same in base_footprint.

        The page draws the grid around the radar, like the top-down view, and the robot's outline
        from the mount. Either may be None while their transforms are not yet known.
        """
        with self.lock:
            self.grid_rate.tick(now)
            self.grid = dict(index=self.grid_count, width=width, height=height,
                             resolution=resolution, origin=origin, frame=frame_id,
                             cells=np.asarray(cells, dtype=np.int8).tobytes(), radar=radar, mount=mount)
            self.grid_count += 1

    def get_frame(self, after):
        with self.lock:
            if self.frame is None or self.frame['index'] <= after:
                return None
            return dict(self.frame, count=self.count, rate=self.rate.value)

    def get_grid(self, after):
        with self.lock:
            if self.grid is None or self.grid['index'] <= after:
                return None
            return dict(self.grid, count=self.grid_count, rate=self.grid_rate.value)


def _handler(store, page):
    class Handler(BaseHTTPRequestHandler):
        def _send(self, code, body=b'', ctype='text/plain', headers=()):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            for k, v in headers:
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            url = urlparse(self.path)
            try:
                after = int(parse_qs(url.query).get('after', ['-1'])[0])
            except ValueError:
                return self._send(400, b'bad query')
            if url.path in ('/', '/index.html'):
                return self._send(200, page, 'text/html; charset=utf-8')
            if url.path == '/api/info':
                info = store.info
                if info is None:
                    return self._send(503, b'waiting for radar/depth/info')
                return self._send(200, json.dumps(info).encode(), 'application/json')
            if url.path == '/api/frame':
                f = store.get_frame(after)
                if f is None:
                    return self._send(204)
                headers = [('X-Index', str(f['index'])), ('X-Time', '%.4f' % f['t']),
                           ('X-Count', str(f['count'])), ('X-Labels', '1' if f['labels'] else '0')]
                if f['rate'] is not None:
                    headers.append(('X-Rate', '%.2f' % f['rate']))
                if f['filter']:
                    headers.append(('X-Filter', f['filter']))
                return self._send(200, f['depth'] + (f['labels'] or b''), 'application/octet-stream', headers)
            if url.path == '/api/grid':
                g = store.get_grid(after)
                if g is None:
                    return self._send(204)
                headers = [('X-Index', str(g['index'])), ('X-Count', str(g['count'])),
                           ('X-Width', str(g['width'])), ('X-Height', str(g['height'])),
                           ('X-Resolution', repr(g['resolution'])),
                           ('X-Origin', '%r %r' % tuple(g['origin'])), ('X-Frame', g['frame'])]
                for name, pose in (('X-Radar', g['radar']), ('X-Mount', g['mount'])):
                    if pose is not None:
                        headers.append((name, '%r %r %r' % tuple(pose)))
                if g['rate'] is not None:
                    headers.append(('X-Rate', '%.2f' % g['rate']))
                return self._send(200, g['cells'], 'application/octet-stream', headers)
            return self._send(404, b'not found')

        def log_message(self, *args):
            pass

    return Handler


def serve(store, page, host='127.0.0.1', port=8765):
    """Start the web server in a daemon thread. Raises OSError if the port is taken."""
    server = ThreadingHTTPServer((host, port), _handler(store, page))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server
