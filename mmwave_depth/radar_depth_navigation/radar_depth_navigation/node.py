"""ROS 2 node: live depth maps from the trained mmWave model (AWR1843BOOST + DCA1000EVM raw I/Q).

Takes the place of the radar's on-chip point cloud (awr1843_driver). The radar runs the chirp
profile the model was trained with (the bundle's radar_profile.json, profile "A"), streams raw
I/Q through the DCA1000, and the newest complete frame goes through the bundle's own
preprocessing and network (mmwave_depth.py, model.onnx) on the GPU.

Published, stamped with the frame's capture time (host clock at its first packet, minus
time_offset), in frame_id radar_link:
  radar/depth/image   sensor_msgs/Image 32FC1, 64 x 128: radial distance in metres along each
                      ray, NaN = no return. Row 0 is the top of the view (rays pointing up),
                      column 0 its left (rays toward radar_link +y). The rays form an
                      equiangular azimuth/elevation grid, not a pinhole camera, so this is not
                      a REP 118 depth image: view it, but do not feed it to depth_image_proc.
  radar/depth/points  sensor_msgs/PointCloud2 x, y, z float32 in radar_link (x forward, y left,
                      z up), organized like the image (height 64, width 128), NaN = no return.
                      Includes the floor and anything else the model sees: not yet obstacles.
  radar/depth/info    std_msgs/String JSON, transient local: model, radar profile, ray grid.
  radar/depth/status  std_msgs/String JSON, once per second: rates, model time, latency.
  radar/classical/points  (classical_cloud:=true) sensor_msgs/PointCloud2 x, y, z, doppler, snr
                      float32 in radar_link, unorganized: a classical radar point cloud of the
                      newest frame (classical.py: the radar demo firmware's FFT + CFAR chain, in
                      numpy, on the same raw frames). Published for every frame it keeps up with
                      (about 35 ms each, own thread), empty clouds included. Its fields are the
                      ones radar_navigation's radar_node reads (x, y, z, doppler).

The radar sends 20 frames/s and the model takes about 0.2 s each, so most frames are skipped.

Parameters: bundle (model bundle directory, required), prefer (auto | cuda | cpu | tensorrt;
auto = CUDA, else CPU), cli_port (empty = the XDS110's interface 00), sys_ip / fpga_ip (empty =
the bundle's dca_config), frame_id, time_offset (s), viewer_port (>0 serves the bundle's
browser viewer on localhost), classical_cloud (publish radar/classical/points), classical_loops
(0 = all 64; fewer coarsens the Doppler like the firmware's 16), classical_max_hz (cap; 0 = none).

Ctrl+C halts the DCA1000 and reboots the radar through it (xwr's documented stop), which
leaves the radar idle. The node owns the radar's command port and the DCA1000 link: do not run
it alongside awr1843_driver, dca1000_driver, radar_viewer or the bundle's live_depth.py.

Needs numpy 1.x (ROS Humble), onnxruntime-gpu and xwr in one Python environment. Start it with
the radar_depth executable, which selects that environment, or depth.launch.py. See
README.md of the radar_depth_navigation package.
"""
import array
import errno
import fcntl
import json
import logging
import os
import sys
import threading
import time
import traceback
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import Header, String

from radar_navigation.driver.radar_device import find_ports
from .bundle import bundle_path, load_module, profile_mismatches, read_json
from .classical import points as classical_points
from .ego_doppler import ChirpTiming, compensate, near_doppler_notch, range_bin_m, speed_at
from .rays import depth_points, ray_directions, summary

FIELDS = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
          for i, name in enumerate(('x', 'y', 'z'))]
CLASSICAL_FIELDS = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                    for i, name in enumerate(('x', 'y', 'z', 'doppler', 'snr'))]
BIG_ENDIAN = sys.byteorder == 'big'


def image_msg(header, depth):
    depth = np.ascontiguousarray(depth, dtype=np.float32)
    msg = Image(header=header, height=depth.shape[0], width=depth.shape[1], encoding='32FC1',
                is_bigendian=BIG_ENDIAN, step=depth.strides[0])
    msg.data = array.array('B', depth.tobytes())     # array.array skips per-byte validation
    return msg


def cloud_msg(header, points):
    points = np.ascontiguousarray(points, dtype=np.float32)
    height, width = points.shape[:2]
    msg = PointCloud2(header=header, height=height, width=width, fields=FIELDS,
                      is_bigendian=BIG_ENDIAN, point_step=12, row_step=12 * width, is_dense=False)
    msg.data = array.array('B', points.tobytes())
    return msg


def unorganized_msg(header, points, fields):
    """(N, len(fields)) float32 rows -> an unorganized PointCloud2 (height 1); N may be 0."""
    points = np.ascontiguousarray(points, dtype=np.float32).reshape(-1, len(fields))
    step = 4 * len(fields)
    msg = PointCloud2(header=header, height=1, width=len(points), fields=fields, is_bigendian=BIG_ENDIAN,
                      point_step=step, row_step=step * len(points), is_dense=True)
    msg.data = array.array('B', points.tobytes())
    return msg


def tolerate_missing_calibdata():
    """Let xwr configure a radar whose firmware has no calibData command.

    xwr ends its radar setup with `calibData 0 0 0` (neither save nor restore RF calibration).
    The lab radar's mmWave SDK 03.04 demo firmware answers "'calibData' is not recognized",
    which xwr treats as fatal. That firmware never saves or restores calibration, so skipping
    the command changes neither the chirps nor the data. Any other rejected command still
    fails. Same workaround as the bundle's live_depth.py, verified on this radar 2026-11-12.
    """
    from xwr.radar.base import XWRBase, XWRError
    if getattr(XWRBase.send, 'tolerates_missing_calibdata', False):
        return
    send = XWRBase.send

    def send_tolerating_calibdata(self, cmd, timeout=10.0):
        try:
            send(self, cmd, timeout=timeout)
        except XWRError as e:
            if not (cmd.startswith('calibData') and 'not recognized' in str(e)):
                raise
            self.log.warning('this firmware has no calibData command; skipped it (the error '
                             'above is expected, and the chirps are unaffected)')

    send_tolerating_calibdata.tolerates_missing_calibdata = True
    XWRBase.send = send_tolerating_calibdata


class RosLogHandler(logging.Handler):
    """Show xwr's Python log records (radar replies, lost packets) in the node's ROS log."""

    def __init__(self, logger):
        super().__init__(level=logging.INFO)
        self.ros = logger

    def emit(self, record):
        text = f'{record.name}: {record.getMessage()}'
        if record.levelno >= logging.ERROR:
            self.ros.error(text)
        elif record.levelno >= logging.WARNING:
            self.ros.warning(text)
        else:
            self.ros.info(text)


class RadarDepth(Node):
    def __init__(self):
        super().__init__('radar_depth')
        p = {name: self.declare_parameter(name, default).value for name, default in dict(
            bundle='', prefer='auto', cli_port='', sys_ip='', fpga_ip='', frame_id='radar_link',
            time_offset=0.0, viewer_port=0, ego_doppler=False, ego_doppler_sign=1, odom_topic='/odom',
            record_raw='', motion_notch_m=0.0, motion_notch_attenuation=0.1,
            motion_notch_min_speed=0.01, classical_cloud=False, classical_loops=0,
            classical_max_hz=20.0).items()}
        if p['ego_doppler_sign'] not in (1, -1):
            raise ValueError('ego_doppler_sign must be 1 or -1')
        self.ego_doppler, self.ego_sign = bool(p['ego_doppler']), int(p['ego_doppler_sign'])
        self.record_dir = os.path.expanduser(p['record_raw']) if p['record_raw'] else ''
        if p['prefer'] not in ('auto', 'cuda', 'cpu', 'tensorrt'):
            raise ValueError(f'prefer must be auto, cuda, cpu or tensorrt, not {p["prefer"]!r}')
        self.frame_id, self.time_offset = p['frame_id'], p['time_offset']
        self.classical = bool(p['classical_cloud'])
        self.classical_loops = int(p['classical_loops']) or None
        self.classical_period = 1.0 / p['classical_max_hz'] if p['classical_max_hz'] > 0 else 0.0
        self.cli_port, self.sys_ip, self.fpga_ip = p['cli_port'], p['sys_ip'], p['fpga_ip']
        logging.getLogger().addHandler(RosLogHandler(self.get_logger()))
        logging.getLogger().setLevel(logging.INFO)

        self.bundle = bundle_path(p['bundle'])
        self.profile = read_json(self.bundle, 'radar_profile.json')
        meta = read_json(self.bundle, 'model.json')
        mismatches = profile_mismatches(meta['radar_profile'], self.profile['xwr_config'])
        if mismatches:
            raise ValueError("radar_profile.json differs from the model's training profile: "
                             + '; '.join(mismatches))

        import onnxruntime
        onnxruntime.set_default_logger_severity(3)    # errors only: the export's ScatterND notes are expected
        self.get_logger().info(f'loading the model from {self.bundle}')
        runner = load_module(self.bundle, 'mmwave_depth')
        self.runner = runner
        self.model = runner.MmwaveDepth(self.bundle, prefer=p['prefer'])
        self.timing = ChirpTiming.from_profile(self.profile)
        self.notch_bins = int(round(p['motion_notch_m'] / range_bin_m(self.profile))) if p['motion_notch_m'] > 0 else 0
        self.notch_att, self.notch_min_speed = float(p['motion_notch_attenuation']), float(p['motion_notch_min_speed'])
        started = time.perf_counter()
        self.model.predict(np.zeros(self.model.frame_shape, dtype=np.int16))  # sets up the GPU kernels
        self.get_logger().info(
            f'model {meta.get("run")} ({meta.get("checkpoint")}) on {self.model.provider}, '
            f'first run {time.perf_counter() - started:.1f} s')
        if self.model.provider == 'CPUExecutionProvider' and p['prefer'] != 'cpu':
            self.get_logger().error('the model is running on the CPU (seconds per frame): '
                                    'onnxruntime found no usable GPU')
        self.directions = ray_directions(self.model.azimuth, self.model.elevation)

        self.image_pub = self.create_publisher(Image, 'radar/depth/image', 5)
        self.points_pub = self.create_publisher(PointCloud2, 'radar/depth/points', 5)
        self.status_pub = self.create_publisher(String, 'radar/depth/status', 10)
        self.classical_pub = (self.create_publisher(PointCloud2, 'radar/classical/points', 5)
                              if self.classical else None)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.info_pub = self.create_publisher(String, 'radar/depth/info', latched)
        self.info_pub.publish(String(data=json.dumps(self.info())))

        self.viewer = self.viewer_server = None
        if p['viewer_port'] > 0:
            self.start_viewer(p['viewer_port'])

        self.system = self.port_lock = None
        self.frames = None
        self.threads = []
        self.lock = threading.Lock()
        self.ready = threading.Event()
        self.stopping = threading.Event()
        self.failed = False
        self.latest = self.last_depth = None
        self.latest_classical = None         # the classical thread's own newest-frame slot
        self.classical_ready = threading.Event()
        self.stats = dict(frames=0, incomplete=0, skipped=0, depth_maps=0, model_s=0.0, latency_s=0.0,
                          compensated=0, uncompensated=0, notched=0, classical_clouds=0, classical_s=0.0,
                          classical_latency_s=0.0, classical_points=0, classical_skipped=0)
        self.odom = deque(maxlen=400)       # (stamp s, forward speed m/s) from odometry
        self.motion = deque(maxlen=400)     # (stamp s, radar speed estimate m/s): |v| + 0.15 |yaw rate|
        self.last_speed = None
        if self.ego_doppler or self.record_dir or self.notch_bins:
            self.create_subscription(Odometry, p['odom_topic'], self.on_odom, 20)
        if self.notch_bins:
            self.get_logger().info(
                f'motion notch ON: while odometry > {self.notch_min_speed:.3f} m/s, non-zero-Doppler energy '
                f'closer than {p["motion_notch_m"]:.2f} m ({self.notch_bins} range bins) x{self.notch_att}')
        if self.record_dir:
            os.makedirs(self.record_dir, exist_ok=False)
            self.recorded = 0
        if self.ego_doppler:
            self.get_logger().info(
                f'ego-motion Doppler compensation ON (sign {self.ego_sign:+d}): forward speed from '
                f'{p["odom_topic"]}; lambda {1e3 * self.timing.wavelength:.3f} mm, chirp '
                f'{1e6 * self.timing.chirp_s:.0f} us, {self.timing.bins(0.05):.2f} Doppler bins at 0.05 m/s')
        self.last_report = (time.monotonic(), dict(self.stats))
        self.last_frame_time = time.monotonic()
        self.create_timer(1.0, self.report)

    def start_viewer(self, port):
        if not os.path.isfile(os.path.join(self.bundle, 'depth_viewer.py')):
            self.get_logger().error('this bundle has no depth_viewer.py; browser viewer not started')
            return
        viewer = load_module(self.bundle, 'depth_viewer')
        source = viewer.LiveSource(self.model)
        try:
            self.viewer_server = viewer.serve(source, port=port)
        except SystemExit as e:                     # serve() exits when the port is taken
            self.get_logger().error(f'browser viewer not started: {e}')
            return
        self.viewer = source

    # ---- hardware -----------------------------------------------------------------------------

    def start(self):
        """Take the radar, configure the DCA1000 and the radar with the training profile, stream."""
        from xwr import XWRSystem
        from xwr.radar.base import XWRError
        tolerate_missing_calibdata()

        cli_port = self.cli_port or find_ports()[0]
        if not cli_port:
            raise RuntimeError('radar command port not found in /dev/serial/by-id; '
                               'check the radar USB cable and power')
        # xwr opens the port without a lock; hold the same lock the other radar drivers take
        # (pyserial exclusive=True), before touching any hardware.
        self.port_lock = os.open(cli_port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            fcntl.flock(self.port_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError(f'{cli_port} is in use by another program (awr1843_driver, '
                               'dca1000_driver or radar_viewer?); stop it first') from None

        capture = dict(self.profile['dca_config'])
        capture.update({key: value for key, value in (('sys_ip', self.sys_ip), ('fpga_ip', self.fpga_ip))
                        if value})
        radar = dict(self.profile['xwr_config'], port=cli_port)
        self.get_logger().info(f'radar profile {self.profile.get("profile_name")} on {cli_port}, '
                               f'DCA1000 at {capture["fpga_ip"]}')
        try:
            self.system = XWRSystem(radar=radar, capture=capture, name='radar_depth')
        except TimeoutError as e:
            raise RuntimeError(f'the DCA1000 at {capture["fpga_ip"]} is not answering; check its '
                               'power, its Ethernet cable and that the dca1000 network connection '
                               'is up') from e
        except OSError as e:
            hint = {errno.EADDRINUSE: f'the DCA1000 ports on {capture["sys_ip"]} are in use by '
                                      'another program (dca1000_driver or live_depth.py?)',
                    errno.EADDRNOTAVAIL: f'this computer has no address {capture["sys_ip"]}; bring '
                                         'up the DCA1000 link: nmcli connection up dca1000'}.get(e.errno)
            if hint:
                raise RuntimeError(hint) from e
            raise
        shape = tuple(self.system.config.raw_shape)
        if shape != tuple(self.model.frame_shape):
            raise ValueError(f'radar frames {shape} do not match the model input {self.model.frame_shape}')

        # Stops a capture left running, reboots the radar through the DCA1000, starts the
        # DCA1000, sends the profile and starts the radar (xwr.XWRSystem.stream).
        try:
            self.frames = self.system.stream()
        except XWRError as e:
            raise RuntimeError(f'the radar rejected its configuration: {e}') from e
        except TimeoutError as e:
            raise RuntimeError('the radar or the DCA1000 stopped answering during setup; check '
                               'the radar power and its USB cable') from e
        self.last_frame_time = time.monotonic()
        self.threads = [threading.Thread(target=self.capture, name='capture', daemon=True),
                        threading.Thread(target=self.infer, name='model', daemon=True)]
        if self.classical:
            self.threads.append(threading.Thread(target=self.classical_loop, name='classical', daemon=True))
        for thread in self.threads:
            thread.start()
        self.get_logger().info('radar streaming; publishing radar/depth/image and radar/depth/points'
                               + (' and radar/classical/points' if self.classical else '')
                               + f' in frame {self.frame_id}')

    def stop_hardware(self):
        """Halt the DCA1000, reboot the radar through it (xwr's documented stop), release both."""
        self.stopping.set()
        self.ready.set()
        self.classical_ready.set()
        if self.system is not None:
            dca = self.system.dca
            for what, action in (('stop the DCA1000', dca.stop), ('reboot the radar', dca.reset_ar_device)):
                try:
                    action()
                except Exception as e:  # noqa: BLE001 -- try every step; report each failure
                    self.get_logger().error(f'could not {what} ({type(e).__name__}: {e}); power-cycle '
                                            'the radar if it does not answer next time')
        for thread in self.threads:
            thread.join(timeout=3.0)                # capture ends within 1 s of the DCA1000 stopping
        if self.system is not None:
            self.system.xwr.port.close()
            if not any(thread.is_alive() for thread in self.threads):   # capture reads data_socket
                self.system.dca.data_socket.close()
                self.system.dca.config_socket.close()
            self.get_logger().info('radar stopped: DCA1000 halted and radar rebooted')
        if self.port_lock is not None:
            os.close(self.port_lock)
            self.port_lock = None
        if self.viewer_server is not None:
            self.viewer_server.shutdown()

    # ---- capture and model (own threads) ------------------------------------------------------

    def capture(self):
        """Keep the newest complete frame for the model; count the rest."""
        reason = 'no data from the DCA1000 for 1 s'
        try:
            for frame in self.frames:
                if self.stopping.is_set():
                    return
                with self.lock:
                    self.stats['frames'] += 1
                    self.last_frame_time = time.monotonic()
                    if not frame.complete:          # lost packets, zero-filled: never seen in training
                        self.stats['incomplete'] += 1
                        continue
                    if self.latest is not None:
                        self.stats['skipped'] += 1
                    self.latest = frame
                    if self.classical:
                        if self.latest_classical is not None:
                            self.stats['classical_skipped'] += 1
                        self.latest_classical = frame
                self.ready.set()
                if self.classical:
                    self.classical_ready.set()
        except Exception as e:  # noqa: BLE001 -- any capture failure ends the node
            reason = f'{type(e).__name__}: {e}'
        if not self.stopping.is_set():
            self.get_logger().fatal(f'radar capture stopped ({reason}). Check the radar power, the '
                                    '60-pin cable and the DCA1000.')
            self.failed = True
        self.ready.set()
        self.classical_ready.set()

    def infer(self):
        """Depth map of the newest frame, published as image and points."""
        while not self.stopping.is_set():
            if not self.ready.wait(timeout=0.5):
                continue
            self.ready.clear()
            with self.lock:
                frame, self.latest = self.latest, None
            if frame is None or self.stopping.is_set():
                continue
            started = time.perf_counter()
            try:
                speed = motion = None
                if self.ego_doppler or self.record_dir or self.notch_bins:
                    with self.lock:
                        history, moving = list(self.odom), list(self.motion)
                    speed = speed_at(history, frame.timestamp - self.time_offset)
                    motion = speed_at(moving, frame.timestamp - self.time_offset)
                q = None
                if self.ego_doppler and speed is not None:
                    q = compensate(self.runner.iq_from_iiqq(self.raw_frame(frame.data)), speed,
                                   self.timing, self.ego_sign)
                notch = bool(self.notch_bins and motion is not None and motion > self.notch_min_speed)
                if notch:       # moving only: at rest the notch itself causes false returns
                    if q is None:
                        q = self.runner.iq_from_iiqq(self.raw_frame(frame.data))
                    q = near_doppler_notch(q, self.notch_bins, self.notch_att)
                    with self.lock:
                        self.stats['notched'] += 1
                depth = self.model.predict(q if q is not None else frame.data)
                with self.lock:
                    self.last_speed = speed
                    if self.ego_doppler:
                        self.stats['compensated' if speed is not None else 'uncompensated'] += 1
                if self.record_dir:
                    self.record(frame, speed, notch, motion)
            except Exception as e:  # noqa: BLE001 -- a model failure ends the node
                self.get_logger().fatal(f'the model failed on a frame: {type(e).__name__}: {e}')
                self.failed = True
                return
            model_s = time.perf_counter() - started
            self.publish(depth, frame.timestamp)
            with self.lock:
                self.stats['depth_maps'] += 1
                self.stats['model_s'] += model_s
                self.stats['latency_s'] += time.time() - frame.timestamp
                self.last_depth = depth

    def classical_loop(self):
        """Classical point cloud (classical.py) of the newest frame, on radar/classical/points."""
        while not self.stopping.is_set():
            if not self.classical_ready.wait(timeout=0.5):
                continue
            self.classical_ready.clear()
            with self.lock:
                frame, self.latest_classical = self.latest_classical, None
            if frame is None or self.stopping.is_set():
                continue
            started = time.perf_counter()
            try:
                points = classical_points(self.runner.iq_from_iiqq(self.raw_frame(frame.data)),
                                          loops=self.classical_loops)
            except Exception as e:  # noqa: BLE001 -- a failure here ends the node, like the model's
                self.get_logger().fatal(f'the classical point cloud failed on a frame: {type(e).__name__}: {e}')
                self.failed = True
                return
            busy = time.perf_counter() - started
            stamp = Time(nanoseconds=round((frame.timestamp - self.time_offset) * 1e9))
            self.classical_pub.publish(unorganized_msg(Header(stamp=stamp.to_msg(), frame_id=self.frame_id),
                                                       points, CLASSICAL_FIELDS))
            with self.lock:
                self.stats['classical_clouds'] += 1
                self.stats['classical_s'] += busy
                self.stats['classical_points'] += len(points)
                self.stats['classical_latency_s'] += time.time() - frame.timestamp
            rest = self.classical_period - (time.perf_counter() - started)
            if rest > 0:
                self.stopping.wait(rest)

    def on_odom(self, msg):
        # twist is in the child frame (base_footprint): linear.x is the forward speed, which is the
        # radar's boresight speed while driving straight (radar_link has no yaw on base_footprint).
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        v, w = float(msg.twist.twist.linear.x), float(msg.twist.twist.angular.z)
        with self.lock:
            self.odom.append((stamp, v))
            # turning in place moves the radar too: it sits ~0.12 m from the turning centre
            self.motion.append((stamp, abs(v) + 0.15 * abs(w)))

    def raw_frame(self, data):
        if isinstance(data, (bytes, bytearray, memoryview)):
            data = np.frombuffer(data, dtype=np.int16)
        return np.asarray(data).reshape(self.model.frame_shape)

    def record(self, frame, speed, notched=False, motion=None):
        """Save the raw frame the model just used, with its capture time and odometry speed."""
        name = f'frame_{self.recorded:05d}.npy'
        np.save(os.path.join(self.record_dir, name), self.raw_frame(frame.data))
        with open(os.path.join(self.record_dir, 'index.jsonl'), 'a') as f:
            f.write(json.dumps(dict(file=name, timestamp=frame.timestamp, speed=speed, motion=motion,
                                    compensated=bool(self.ego_doppler and speed is not None),
                                    notched=bool(notched))) + '\n')
        self.recorded += 1

    def publish(self, depth, timestamp):
        stamp = Time(nanoseconds=round((timestamp - self.time_offset) * 1e9))
        header = Header(stamp=stamp.to_msg(), frame_id=self.frame_id)
        self.image_pub.publish(image_msg(header, depth))
        self.points_pub.publish(cloud_msg(header, depth_points(depth, self.directions)))
        if self.viewer is not None:
            self.viewer.publish(depth, timestamp)

    # ---- reporting (executor) -----------------------------------------------------------------

    def report(self):
        now = time.monotonic()
        with self.lock:
            stats, depth, last_frame = dict(self.stats), self.last_depth, self.last_frame_time
        then, before = self.last_report
        self.last_report = (now, stats)
        span = max(now - then, 1e-6)
        maps = stats['depth_maps'] - before['depth_maps']

        def per_map_ms(key):
            return round(1e3 * (stats[key] - before[key]) / maps, 1) if maps else None

        status = dict(radar_hz=round((stats['frames'] - before['frames']) / span, 2),
                      depth_hz=round(maps / span, 2), model_ms=per_map_ms('model_s'),
                      latency_ms=per_map_ms('latency_s'), frames=stats['frames'],
                      incomplete_frames=stats['incomplete'], skipped_frames=stats['skipped'],
                      depth_maps=stats['depth_maps'], provider=self.model.provider,
                      ego_doppler=self.ego_doppler, compensated=stats['compensated'],
                      uncompensated=stats['uncompensated'], speed_mps=self.last_speed,
                      motion_notch_m=round(self.notch_bins * range_bin_m(self.profile), 3), notched=stats['notched'],
                      **(summary(depth) if depth is not None else {}))
        if self.classical:
            clouds = stats['classical_clouds'] - before['classical_clouds']

            def per_cloud(key, scale=1.0):
                return round(scale * (stats[key] - before[key]) / clouds, 1) if clouds else None

            status['classical'] = dict(hz=round(clouds / span, 2), ms=per_cloud('classical_s', 1e3),
                                       latency_ms=per_cloud('classical_latency_s', 1e3),
                                       points_per_cloud=per_cloud('classical_points'),
                                       clouds=stats['classical_clouds'], skipped_frames=stats['classical_skipped'],
                                       loops=self.classical_loops or 64)
        self.status_pub.publish(String(data=json.dumps(status)))
        if not self.threads:
            return
        if now - last_frame > 2.0:
            self.get_logger().warning(f'no radar frames for {now - last_frame:.0f} s',
                                      throttle_duration_sec=10.0)
        elif maps:
            self.get_logger().info(
                f'depth {status["depth_hz"]:.1f} Hz from radar {status["radar_hz"]:.1f} Hz; model '
                f'{status["model_ms"]} ms, latency {status["latency_ms"]} ms; returns '
                f'{100 * status["returns"]:.0f}%, median {status["median_m"]} m, nearest '
                f'{status["nearest_m"]} m' + (
                    f'; classical cloud {status["classical"]["hz"]:.1f} Hz, {status["classical"]["ms"]} ms, '
                    f'{status["classical"]["points_per_cloud"]} points' if self.classical else ''),
                throttle_duration_sec=10.0)

    def info(self):
        m, meta = self.model, self.model.meta
        return dict(
            bundle=self.bundle, run=meta.get('run'), checkpoint=meta.get('checkpoint'),
            git_rev=meta.get('git_rev'), provider=m.provider,
            radar_profile=dict(name=self.profile.get('profile_name'), **self.profile['xwr_config']),
            frame_id=self.frame_id,
            image=dict(encoding='32FC1', value='radial distance along each ray in metres; NaN = no return',
                       rows='elevation_rad, row 0 at the top', columns='azimuth_rad, column 0 at the left'),
            points='x, y, z float32 in frame_id (x forward, y left, z up), organized like the image',
            azimuth_rad=[round(float(a), 6) for a in m.azimuth],
            elevation_rad=[round(float(e), 6) for e in m.elevation],
            angle_signs='model convention: azimuth + = right (frame_id -y), elevation + = down (-z)',
            range_bin_m=m.range_bin_m, max_range_m=m.n_rng * m.range_bin_m,
            classical=(dict(topic='radar/classical/points', fields='x, y, z, doppler (m/s), snr (dB over the '
                            'range-Doppler median) float32 in frame_id, unorganized', loops=self.classical_loops or 64,
                            chain='range/Doppler FFT (Hann), CFAR range CASO 8/4/15 dB + Doppler CA 4/2/15 dB, '
                            'peak grouping, azimuth FFT over 8 elements, elevation from the TX1 row')
                       if self.classical else None),
            origin='the training rig camera, about 4 cm from radar0; treated as frame_id',
            unverified=['radar mounted like radar0 on the training rig: upright, horizontal, facing '
                        'forward (left objects on the image left, the floor at the bottom)',
                        'depth accuracy at the robot height and in its environments'])


def main():
    from radar_navigation.lifecycle import begin_cleanup, initialize
    requested = initialize()
    node = None
    try:
        node = RadarDepth()
        if not requested.is_set():
            node.start()
    except Exception as e:  # noqa: BLE001 -- any setup failure: report, release hardware, exit 1
        logger = node.get_logger() if node is not None else rclpy.logging.get_logger('radar_depth')
        expected = isinstance(e, (RuntimeError, ValueError, FileNotFoundError))
        logger.fatal(str(e) if expected else traceback.format_exc())
        begin_cleanup()
        if node is not None:
            node.stop_hardware()
            node.destroy_node()
        rclpy.try_shutdown()
        raise SystemExit(1)
    try:
        while rclpy.ok() and not requested.is_set() and not node.failed:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        begin_cleanup()
        failed = node.failed
        try:
            node.stop_hardware()
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    if failed:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
