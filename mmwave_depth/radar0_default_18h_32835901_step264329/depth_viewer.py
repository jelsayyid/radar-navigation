#!/usr/bin/env python3
"""Browser viewer for mmWave model depth maps, recorded or live.

Replay a saved file (from `live_depth.py --save` or `mmwave_depth.py session`):

    python depth_viewer.py live_depth.npz          # then open http://localhost:8765

Watch the radar live:

    python live_depth.py --view                    # same page, updating as frames arrive

The page shows the depth image (the camera's view), a top-down view of where
each ray's return lies, summary numbers, and a table view. VS Code forwards the
port to your laptop automatically (see its PORTS tab). The server only listens
on localhost unless you pass --host 0.0.0.0.

Needs only numpy and the Python standard library.
"""

import argparse
import json
import math
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PAGE = os.path.join(HERE, "depth_viewer.html")
DEFAULT_PORT = 8765


def _grid_from_bundle(bundle):
    """Azimuth/elevation (rad), range bin and max range from model.json."""
    with open(os.path.join(bundle, "model.json")) as f:
        meta = json.load(f)
    g = meta["grid"]
    d_az = (g["az_max_rad"] - g["az_min_rad"]) / g["n_az"]
    d_el = (g["el_max_rad"] - g["el_min_rad"]) / g["n_el"]
    az = g["az_min_rad"] + (np.arange(g["n_az"]) + 0.5) * d_az
    el = g["el_min_rad"] + (np.arange(g["n_el"]) + 0.5) * d_el
    model = "%s (%s)" % (meta.get("run", "?"), meta.get("checkpoint", "?"))
    return az, el, g["range_bin_m"], g["n_range"] * g["range_bin_m"], model


class _Source:
    """What the page reads: fixed info, plus frames by index."""

    def __init__(self, azimuth, elevation, range_bin_m, max_range_m, mode,
                 title, model):
        self.azimuth = np.asarray(azimuth, dtype=np.float64)
        self.elevation = np.asarray(elevation, dtype=np.float64)
        self.base_info = {
            "mode": mode, "title": title, "model": model,
            "n_el": len(self.elevation), "n_az": len(self.azimuth),
            # Model convention: azimuth + = right, elevation + = down.
            "azimuth_deg": np.degrees(self.azimuth).round(4).tolist(),
            "elevation_deg": np.degrees(self.elevation).round(4).tolist(),
            "range_bin_m": float(range_bin_m),
            "max_range_m": float(max_range_m),
        }

    def info(self):
        return dict(self.base_info)

    def frame(self, index, after):
        """-> (index, seconds since start, count, rate_hz, depth) or None."""
        raise NotImplementedError


class ReplaySource(_Source):
    """Depth maps saved in an .npz (`depth_m`: frames x el x az, metres)."""

    def __init__(self, path, bundle=HERE):
        data = np.load(path)
        self.depth = data["depth_m"]
        if self.depth.ndim != 3 or len(self.depth) == 0:
            raise ValueError("%s: depth_m should be (frames, el, az), got %s"
                             % (path, self.depth.shape))
        n = len(self.depth)
        ts = data["timestamps"].astype(np.float64) if "timestamps" in data \
            else np.arange(n) * 0.2
        self.times = ts - ts[0]
        try:
            az, el, rbin, rmax, model = _grid_from_bundle(bundle)
        except (OSError, KeyError, ValueError):
            az = el = None
            rbin, rmax, model = 0.1728508, 64 * 0.1728508, "unknown model"
        if "azimuth_rad" in data and "elevation_rad" in data:
            az, el = data["azimuth_rad"], data["elevation_rad"]
        if az is None:
            sys.exit("%s has no azimuth_rad/elevation_rad and no model.json "
                     "was found; pass --bundle" % path)
        super().__init__(az, el, rbin, rmax, "replay",
                         os.path.basename(path), model)
        self.base_info["n_frames"] = n
        self.base_info["times_s"] = self.times.round(4).tolist()

    def frame(self, index, after):
        n = len(self.depth)
        index = n - 1 if index < 0 else min(index, n - 1)
        return (index, float(self.times[index]), n, None,
                self.depth[index].astype(np.float32))


class LiveSource(_Source):
    """Latest depth map from a running capture; call publish() per frame."""

    def __init__(self, model):
        meta = model.meta
        super().__init__(
            model.azimuth, model.elevation, model.range_bin_m,
            model.n_rng * model.range_bin_m, "live", "Live from the radar",
            "%s (%s)" % (meta.get("run", "?"), meta.get("checkpoint", "?")))
        self._lock = threading.Lock()
        self._latest = None
        self._count = 0
        self._t0 = None
        self._last_wall = None
        self._rate = None

    def publish(self, depth, timestamp):
        now = time.monotonic()
        with self._lock:
            if self._t0 is None:
                self._t0 = timestamp
            if self._last_wall is not None and now > self._last_wall:
                inst = 1.0 / (now - self._last_wall)
                self._rate = inst if self._rate is None \
                    else 0.8 * self._rate + 0.2 * inst
            self._last_wall = now
            self._latest = (self._count, float(timestamp - self._t0),
                            np.asarray(depth, dtype=np.float32).copy())
            self._count += 1

    def frame(self, index, after):
        with self._lock:
            if self._latest is None or self._latest[0] <= after:
                return None
            i, t, depth = self._latest
            return i, t, self._count, self._rate, depth


def _handler(source, page):
    class Handler(BaseHTTPRequestHandler):
        def _send(self, code, body=b"", ctype="text/plain", headers=()):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for k, v in headers:
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            url = urlparse(self.path)
            if url.path in ("/", "/index.html"):
                self._send(200, page, "text/html; charset=utf-8")
            elif url.path == "/api/info":
                self._send(200, json.dumps(source.info()).encode(),
                           "application/json")
            elif url.path == "/api/frame":
                q = parse_qs(url.query)
                try:
                    index = int(q.get("i", ["-1"])[0])
                    after = int(q.get("after", ["-1"])[0])
                except ValueError:
                    return self._send(400, b"bad query")
                got = source.frame(index, after)
                if got is None:
                    return self._send(204)
                i, t, count, rate, depth = got
                headers = [("X-Index", str(i)), ("X-Time", "%.4f" % t),
                           ("X-Count", str(count))]
                if rate is not None and math.isfinite(rate):
                    headers.append(("X-Rate", "%.2f" % rate))
                self._send(200, depth.astype("<f4").tobytes(),
                           "application/octet-stream", headers)
            else:
                self._send(404, b"not found")

        def log_message(self, *args):  # keep the terminal for the capture
            pass

    return Handler


def serve(source, host="127.0.0.1", port=DEFAULT_PORT, block=False):
    """Start the viewer server; in a background thread unless block=True."""
    with open(PAGE, "rb") as f:
        page = f.read()
    try:
        server = ThreadingHTTPServer((host, port), _handler(source, page))
    except OSError as e:
        sys.exit("viewer: cannot listen on %s:%d (%s); choose another port"
                 % (host, port, e.strerror))
    server.daemon_threads = True
    shown = "localhost" if host in ("127.0.0.1", "0.0.0.0") else host
    print("viewer    http://%s:%d  (in VS Code: PORTS tab, or the pop-up, "
          "opens it on your laptop)" % (shown, server.server_address[1]),
          flush=True)
    if block:
        server.serve_forever()
    else:
        threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


def main():
    parser = argparse.ArgumentParser(
        description=__doc__.split("\n\n")[0],
        formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    parser.add_argument("npz", help="saved depth maps (.npz with depth_m)")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--host", default="127.0.0.1",
                        help="0.0.0.0 to allow other computers to connect")
    parser.add_argument("--bundle", default=HERE,
                        help="model bundle with model.json (default: here)")
    args = parser.parse_args()
    source = ReplaySource(args.npz, args.bundle)
    print("replay    %s: %d depth maps over %.1f s" % (
        args.npz, len(source.depth), source.times[-1]))
    try:
        serve(source, args.host, args.port, block=True)
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
