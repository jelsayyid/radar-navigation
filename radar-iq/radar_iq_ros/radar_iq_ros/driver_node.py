"""ROS 2 node: raw I/Q from the AWR1843BOOST + DCA1000EVM, live, with range/Doppler/azimuth spectra.

Capture is radar_iq.capture.RawRadar and processing is radar_iq.dsp; this node only moves
their results onto topics. The radar's on-chip point cloud is not used.

Published, all with frame_id (default radar_link):
  radar/raw_iq         sensor_msgs/Image, encoding 16SC2: one complete frame, int16 I and Q.
                       Row = chirp * n_rx + rx, column = sample (publish_raw:=true)
  radar/dca_info       std_msgs/String JSON, transient local: frame layout, radar settings and
                       the axis values of the spectra below
  radar/range_azimuth  sensor_msgs/Image 32FC1, dB: rows = range bins, columns = angle bins
  radar/range_doppler  sensor_msgs/Image 32FC1, dB: rows = range bins, columns = Doppler bins
  radar/heatmap        sensor_msgs/Image mono8: bird's-eye view, forward up, left on the left
  radar/heatmap_grid   nav_msgs/OccupancyGrid: the same view, for RViz. Display only: values are
                       scaled signal strength, not occupancy probabilities
  radar/points         sensor_msgs/PointCloud2: detections on range_azimuth (radar_iq.dsp.detection),
                       float32 fields x, y, z, velocity, snr, noise. z is 0 (no elevation yet)
  radar/dca_status     std_msgs/String JSON, once per second

Frames with lost packets are counted and not published. Processing always takes the newest
frame, so a slow consumer skips frames; raw_iq still gets every complete frame.
Timestamps are the host time at which each frame's last packet arrived, minus time_offset.

The detection parameters (DETECTION_PARAMS) can be changed while running, e.g.
  ros2 param set /radar_iq_driver floor_db 25.0
"""
import array
import json
import os
import threading
import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.msg import SetParametersResult
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import Header, String

from radar_iq.capture import DEFAULT_CFG, RawRadar
from radar_iq.capture.dca1000 import DCA_IP, HOST_IP
from radar_iq.dsp import POINT_DTYPE, BevProjector, CfarDetector, RadarProcessor, display_level

# ROS parameter -> CfarDetector argument; all can be changed at run time.
DETECTION_PARAMS = dict(floor_db='floor_db', cfar_db='cfar_db', sidelobe_db='sidelobe_db',
                        cfar_guard='guard', cfar_train='train', cfar_rank='rank',
                        floor_percentile='floor_percentile', max_points='max_points')
POINT_FIELDS = [PointField(name=name, offset=POINT_DTYPE.fields[name][1],
                           datatype=PointField.FLOAT32, count=1) for name in POINT_DTYPE.names]


def image(header, values, encoding):
    values = np.ascontiguousarray(values)
    msg = Image(header=header, height=values.shape[0], width=values.shape[1], encoding=encoding,
                is_bigendian=0, step=values.strides[0])
    msg.data = array.array('B', values.tobytes())    # array.array skips per-byte validation
    return msg


def cloud(header, points):
    """POINT_DTYPE array -> unordered PointCloud2 (height 1)."""
    msg = PointCloud2(header=header, height=1, width=len(points), fields=POINT_FIELDS,
                      is_bigendian=False, point_step=POINT_DTYPE.itemsize,
                      row_step=POINT_DTYPE.itemsize * len(points), is_dense=True)
    msg.data = array.array('B', np.ascontiguousarray(points, POINT_DTYPE).tobytes())
    return msg


class RadarIqDriver(Node):
    def __init__(self):
        super().__init__('radar_iq_driver')
        p = {name: self.declare_parameter(name, default).value for name, default in dict(
            cfg_file=str(DEFAULT_CFG), cli_port='', host_ip=HOST_IP, dca_ip=DCA_IP,
            frame_id='radar_link', time_offset=0.0, publish_raw=True, max_range=8.0,
            min_range=0.25, angle_bins=64, angle_sign=1, fov_deg=60.0, bev_resolution=0.05,
            dynamic_range_db=35.0, floor_db=20.0, cfar_db=3.0, sidelobe_db=25.0, cfar_guard=2,
            cfar_train=8, cfar_rank=0.75, floor_percentile=25.0, max_points=256).items()}
        self.frame_id, self.publish_raw = p['frame_id'], p['publish_raw']
        self.time_offset = Duration(seconds=p['time_offset'])
        self.dynamic_range_db = p['dynamic_range_db']
        self.cfg_file = p['cfg_file']

        self.radar = RawRadar(p['cfg_file'], p['cli_port'] or None, p['host_ip'], p['dca_ip'])
        self.cfg = self.radar.cfg
        self.processor = RadarProcessor(self.cfg, angle_bins=p['angle_bins'],
                                        max_range=p['max_range'], angle_sign=p['angle_sign'])
        self.bev = BevProjector(self.processor, p['bev_resolution'], p['min_range'], p['fov_deg'])
        self.detector = self.make_detector({k: p[k] for k in DETECTION_PARAMS},
                                           p['min_range'], p['fov_deg'])
        self.get_logger().info(f'radar profile: {self.cfg.summary()}')

        self.raw_pub = self.create_publisher(Image, 'radar/raw_iq', 10)
        self.ra_pub = self.create_publisher(Image, 'radar/range_azimuth', 5)
        self.rd_pub = self.create_publisher(Image, 'radar/range_doppler', 5)
        self.heat_pub = self.create_publisher(Image, 'radar/heatmap', 5)
        self.grid_pub = self.create_publisher(OccupancyGrid, 'radar/heatmap_grid', 5)
        self.points_pub = self.create_publisher(PointCloud2, 'radar/points', 5)
        self.status_pub = self.create_publisher(String, 'radar/dca_status', 10)
        self.info_pub = self.create_publisher(String, 'radar/dca_info',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        self.lock = threading.Lock()
        self.stopping = threading.Event()
        self.failed = False
        self.latest = None
        self.stats = dict(frames=0, incomplete=0, processed=0, skipped=0, processing_s=0.0, points=0)
        self.last_report = (time.monotonic(), 0, 0, 0.0)
        self.last_frame_time = time.monotonic()

        self.radar.start()
        self.get_logger().info(f'DCA1000 FPGA {self.radar.fpga_version}; radar streaming raw frames '
                               f'(command port {self.radar.cli_port})')
        if self.radar.rcvbuf < 4 * self.cfg.frame_bytes:
            self.get_logger().warn(
                f'UDP receive buffer is {self.radar.rcvbuf >> 10} KB, under 4 frames; packets may be '
                'lost. Raise it: sudo sysctl -w net.core.rmem_max=33554432')
        self.publish_info()
        self.thread = threading.Thread(target=self.receive, daemon=True)
        self.thread.start()
        self.create_timer(0.01, self.process)
        self.create_timer(1.0, self.report)
        self.add_on_set_parameters_callback(self.on_parameters)

    def make_detector(self, params, min_range, fov_deg):
        return CfarDetector(self.processor, min_range=min_range, fov_deg=fov_deg,
                            **{DETECTION_PARAMS[k]: v for k, v in params.items()})

    def on_parameters(self, changes):
        """Apply detection parameter changes at run time; other parameters need a restart."""
        d = self.detector
        current = {k: getattr(d, arg) for k, arg in DETECTION_PARAMS.items()}
        for c in changes:
            if c.name not in DETECTION_PARAMS:
                return SetParametersResult(successful=False,
                                           reason=f'{c.name} takes effect only at start-up')
            current[c.name] = c.value
        try:
            detector = self.make_detector(current, d.min_range, d.fov_deg)
        except (TypeError, ValueError) as e:
            return SetParametersResult(successful=False, reason=str(e))
        self.detector = detector          # process() runs on this same executor thread
        self.get_logger().info('detection: ' + ', '.join(f'{c.name}={c.value}' for c in changes))
        self.publish_info()
        return SetParametersResult(successful=True)

    def publish_info(self):
        self.info_pub.publish(String(data=json.dumps(self.info(self.cfg_file))))

    def shutdown(self):
        """Stop chirping, let the receiver run dry, then release the radar and DCA1000."""
        self.stopping.set()
        self.radar.stop_sensor()
        self.thread.join(timeout=3.0)
        self.radar.stop()

    # ---- receiving (own thread) ---------------------------------------------------------------

    def receive(self):
        try:
            for frame in self.radar.frames(timeout=1.0, first_timeout=10.0):
                if self.stopping.is_set():
                    return
                stamp = self.get_clock().now() - self.time_offset
                self.last_frame_time = time.monotonic()
                self.stats['frames'] += 1
                if not frame.complete:
                    self.stats['incomplete'] += 1
                    self.get_logger().warn(f'frame {frame.index}: {frame.lost_bytes} bytes lost; '
                                           'not published', throttle_duration_sec=2.0)
                    continue
                pairs = frame.iq_pairs()
                if self.publish_raw:
                    header = Header(stamp=stamp.to_msg(), frame_id=self.frame_id)
                    self.raw_pub.publish(image(header, pairs.reshape(
                        self.cfg.n_chirps * self.cfg.n_rx, self.cfg.n_samples, 2), '16SC2'))
                with self.lock:
                    if self.latest is not None:
                        self.stats['skipped'] += 1
                    self.latest = (stamp, pairs)
        except OSError as e:                      # includes TimeoutError, and a closed socket
            if not self.stopping.is_set():
                self.get_logger().fatal(f'DCA1000 stream stopped: {e}. Check the 60-pin ribbon '
                                        'cable, the radar power and the DCA1000 DIP switches.')
                self.failed = True

    # ---- processing (executor) ----------------------------------------------------------------

    def process(self):
        with self.lock:
            item, self.latest = self.latest, None
        if item is None:
            return
        stamp, pairs = item
        started = time.perf_counter()
        iq = np.empty(len(pairs), np.complex64)
        iq.real, iq.imag = pairs[:, 0], pairs[:, 1]
        spectra = self.processor.process(iq)
        header = Header(stamp=stamp.to_msg(), frame_id=self.frame_id)
        points = self.detector.detect(spectra)
        self.points_pub.publish(cloud(header, points))
        self.stats['points'] = len(points)
        self.ra_pub.publish(image(header, spectra.range_azimuth_db.astype(np.float32), '32FC1'))
        self.rd_pub.publish(image(header, spectra.range_doppler_db.astype(np.float32), '32FC1'))

        level = display_level(self.bev.project(spectra.range_azimuth_db), self.bev.valid,
                              self.dynamic_range_db)
        # Grid rows run right->left along y and columns forward along x; for the picture,
        # put forward at the top and the robot's left on the left.
        self.heat_pub.publish(image(header, (level.T[::-1, ::-1] * 255).astype(np.uint8), 'mono8'))
        grid = OccupancyGrid(header=header)
        grid.info.map_load_time = header.stamp
        grid.info.resolution = self.bev.resolution
        grid.info.width, grid.info.height = self.bev.nx, self.bev.ny
        grid.info.origin.position.x, grid.info.origin.position.y = self.bev.origin
        grid.info.origin.orientation.w = 1.0
        cells = np.where(self.bev.valid, np.rint(level * 100), -1).astype(np.int8)
        grid.data = array.array('b', cells.tobytes())
        self.grid_pub.publish(grid)
        self.stats['processed'] += 1
        self.stats['processing_s'] += time.perf_counter() - started

    def report(self):
        now = time.monotonic()
        then, frames, processed, busy = self.last_report
        s = self.stats
        done = s['processed'] - processed
        status = dict(fps=round((s['frames'] - frames) / max(now - then, 1e-6), 2),
                      frames=s['frames'], incomplete_frames=s['incomplete'],
                      processed=s['processed'], skipped_by_processing=s['skipped'],
                      processing_ms=round(1e3 * (s['processing_s'] - busy) / done, 1) if done else None,
                      points=s['points'],
                      **self.radar.stats)
        self.status_pub.publish(String(data=json.dumps(status)))
        self.last_report = (now, s['frames'], s['processed'], s['processing_s'])
        if now - self.last_frame_time > 2.0:
            self.get_logger().warn(f'no radar frames for {now - self.last_frame_time:.0f} s',
                                   throttle_duration_sec=10.0)

    def info(self, cfg_file):
        c, p = self.cfg, self.processor
        return dict(
            cfg_file=os.path.abspath(cfg_file), cfg_lines=c.lines, fpga_version=self.radar.fpga_version,
            raw_iq=dict(encoding='16SC2', rows='chirp * n_rx + rx', columns='sample',
                        channels='I, Q (int16)', chirps_run='loop after loop, cfg TX order in each loop'),
            n_loops=c.n_loops, chirps_per_loop=c.chirps_per_loop, chirp_tx_masks=c.chirp_tx_masks,
            n_rx=c.n_rx, n_samples=c.n_samples, frame_period_ms=c.frame_period_ms,
            start_ghz=c.start_ghz, slope_mhz_us=c.slope_mhz_us, sample_rate_ksps=c.sample_rate_ksps,
            idle_us=c.idle_us, adc_start_us=c.adc_start_us, ramp_end_us=c.ramp_end_us,
            wavelength_m=p.wavelength, range_bin_m=p.range_bin, velocity_bin_m_s=p.velocity_bin,
            range_azimuth_rows_m=[round(float(r), 4) for r in p.ranges],
            range_azimuth_columns_sin_angle=[round(float(s), 5) for s in p.sin_angles],
            range_doppler_columns_m_s=[round(float(v), 4) for v in p.velocities],
            angle_sign=p.angle_sign, min_range=self.detector.min_range, fov_deg=self.detector.fov_deg,
            dynamic_range_db=self.dynamic_range_db,
            points=dict(fields=list(POINT_DTYPE.names), detection=self.detector.params(),
                        units=dict(x='m', y='m', z='m (0: no elevation yet)', velocity='m/s radial',
                                   snr='dB above the noise floor', noise='noise floor, dB')),
            unverified=['sign of azimuth (angle_sign)', 'physical sign of Doppler',
                        'per-channel phase calibration'])


def main():
    from .lifecycle import begin_cleanup, initialize
    requested = initialize()
    try:
        node = RadarIqDriver()
    except (RuntimeError, OSError, ValueError) as e:     # serial errors are OSErrors
        rclpy.logging.get_logger('radar_iq_driver').fatal(str(e))
        rclpy.try_shutdown()
        raise SystemExit(1)
    try:
        while rclpy.ok() and not requested.is_set() and not node.failed:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        begin_cleanup()
        failed = node.failed
        try:
            node.shutdown()
            node.get_logger().info('radar stopped')
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    if failed:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
