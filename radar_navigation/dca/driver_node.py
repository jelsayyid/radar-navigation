"""ROS 2 driver: AWR1843BOOST raw ADC frames streamed live through a TI DCA1000EVM.

The radar is configured over its XDS110 command port (USB interface 00) with an mmWave SDK 3.x
demo .cfg that streams raw ADC samples over LVDS ("lvdsStreamCfg -1 0 1 0"). The DCA1000 is
configured over Ethernet and forwards each frame to this host as UDP (see dca1000.py). The
radar's on-chip point cloud is not used.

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
  radar/dca_status     std_msgs/String JSON, once per second

Frames with lost packets are counted and not published. Processing always takes the newest
frame, so a slow consumer skips frames; raw_iq still gets every complete frame.

Timestamps are the host time at which each frame's last packet arrived, minus time_offset;
the DCA1000 stream carries no hardware time.
"""
import array
import json
import os
import threading
import time

import numpy as np
import rclpy
import serial
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image
from std_msgs.msg import Header, String

from ..driver.radar_device import PROMPT, RadarCli, find_ports
from .dca1000 import DCA1000, DCA_IP, HOST_IP, RadarConfig
from .processing import BevProjector, RadarProcessor, display_level, iq_pairs


def image(header, values, encoding):
    values = np.ascontiguousarray(values)
    msg = Image(header=header, height=values.shape[0], width=values.shape[1], encoding=encoding,
                is_bigendian=0, step=values.strides[0])
    msg.data = array.array('B', values.tobytes())    # array.array skips per-byte validation
    return msg


class DcaDriver(Node):
    def __init__(self):
        super().__init__('dca1000_driver')
        share = get_package_share_directory('radar_navigation')
        p = {name: self.declare_parameter(name, default).value for name, default in dict(
            cfg_file=os.path.join(share, 'config', 'awr1843_raw.cfg'), cli_port='',
            host_ip=HOST_IP, dca_ip=DCA_IP, frame_id='radar_link', time_offset=0.0,
            publish_raw=True, max_range=8.0, min_range=0.25, angle_bins=64, angle_sign=1,
            fov_deg=60.0, bev_resolution=0.05, dynamic_range_db=35.0).items()}
        self.frame_id, self.publish_raw = p['frame_id'], p['publish_raw']
        self.time_offset = Duration(seconds=p['time_offset'])
        self.dynamic_range_db = p['dynamic_range_db']

        self.cfg = RadarConfig(p['cfg_file'])
        if not self.cfg.raw_lvds:
            raise ValueError(f'{p["cfg_file"]}: needs "lvdsStreamCfg -1 0 1 0" to stream raw ADC data')
        self.processor = RadarProcessor(self.cfg, angle_bins=p['angle_bins'],
                                        max_range=p['max_range'], angle_sign=p['angle_sign'])
        self.bev = BevProjector(self.processor, p['bev_resolution'], p['min_range'], p['fov_deg'])
        self.get_logger().info(f'radar profile: {self.cfg.summary()}')

        self.raw_pub = self.create_publisher(Image, 'radar/raw_iq', 10)
        self.ra_pub = self.create_publisher(Image, 'radar/range_azimuth', 5)
        self.rd_pub = self.create_publisher(Image, 'radar/range_doppler', 5)
        self.heat_pub = self.create_publisher(Image, 'radar/heatmap', 5)
        self.grid_pub = self.create_publisher(OccupancyGrid, 'radar/heatmap_grid', 5)
        self.status_pub = self.create_publisher(String, 'radar/dca_status', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.info_pub = self.create_publisher(String, 'radar/dca_info', latched)

        self.lock = threading.Lock()
        self.stopping = threading.Event()
        self.failed = False
        self.latest = None
        self.thread = None
        self.stats = dict(frames=0, incomplete=0, processed=0, skipped=0, processing_s=0.0)
        self.last_report = (time.monotonic(), 0, 0, 0.0)
        self.last_frame_time = time.monotonic()
        self.cli = self.dca = None
        try:
            self.start(p['cli_port'], p['host_ip'], p['dca_ip'])
        except Exception:
            self.stop_hardware()
            raise
        self.info_pub.publish(String(data=json.dumps(self.info(p['cfg_file']))))
        self.thread = threading.Thread(target=self.receive, daemon=True)
        self.thread.start()
        self.create_timer(0.01, self.process)
        self.create_timer(1.0, self.report)

    # ---- hardware -----------------------------------------------------------------------------

    def start(self, cli_port, host_ip, dca_ip):
        cli_port = cli_port or find_ports()[0]
        if not cli_port:
            raise RuntimeError('radar command port not found in /dev/serial/by-id; '
                               'check the radar USB cable and power')
        self.cli = RadarCli(cli_port)
        self.dca = DCA1000(host_ip, dca_ip)
        if self.dca.rcvbuf < 4 * self.cfg.frame_bytes:
            self.get_logger().warn(
                f'UDP receive buffer is {self.dca.rcvbuf >> 10} KB, under 4 frames; packets may be '
                'lost. Raise it: sudo sysctl -w net.core.rmem_max=33554432')
        self.dca.connect()
        major, minor, _ = self.dca.fpga_version()
        self.fpga = f'{major}.{minor}'
        self.dca.stop_record()                    # in case an earlier run was interrupted
        self.dca.configure_fpga(lvds_lanes=2)
        self.dca.configure_packets()
        self.get_logger().info(f'DCA1000 (FPGA {self.fpga}) configured; configuring radar on {cli_port}')

        self.cli.serial.reset_input_buffer()
        if PROMPT.decode() not in self.cli.command('', timeout=1.0):
            raise RuntimeError('radar is not answering on its command port; '
                               'check its 5 V power or press its NRST button')
        for line in self.cfg.lines:
            if line.split()[0] == 'sensorStart':
                continue
            reply = self.cli.command(line)
            if 'Done' not in reply and line.split()[0] not in ('sensorStop', 'flushCfg'):
                raise RuntimeError(f'radar rejected "{line}": {reply.strip()}')
        self.dca.drain()
        self.dca.start_record()                   # armed before the radar starts: frame 0, chirp 0
        reply = self.cli.command('sensorStart', timeout=10.0)
        if 'Done' not in reply:
            raise RuntimeError(f'radar rejected sensorStart: {reply.strip()}')
        self.get_logger().info('radar streaming raw frames')

    def stop_hardware(self):
        self.stopping.set()
        if self.cli is not None:
            try:
                self.cli.command('sensorStop')
            except (OSError, serial.SerialException):
                pass
        if self.thread is not None:
            self.thread.join(timeout=3.0)         # it stops within one packet timeout
        if self.dca is not None:
            self.dca.stop_record()
            self.dca.close()
        if self.cli is not None:
            self.cli.close()

    # ---- receiving (own thread) ---------------------------------------------------------------

    def receive(self):
        try:
            for frame in self.dca.frames(self.cfg.frame_bytes, timeout=1.0, first_timeout=10.0):
                if self.stopping.is_set():
                    return
                stamp = self.get_clock().now() - self.time_offset
                self.last_frame_time = time.monotonic()
                self.stats['frames'] += 1
                if frame.lost_bytes:
                    self.stats['incomplete'] += 1
                    self.get_logger().warn(f'frame {frame.index}: {frame.lost_bytes} bytes lost; '
                                           'not published', throttle_duration_sec=2.0)
                    continue
                pairs = iq_pairs(frame.data, self.cfg.q_first)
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
        iq = pairs[:, 0].astype(np.float32) + 1j * pairs[:, 1].astype(np.float32)
        spectra = self.processor.process(iq)
        header = Header(stamp=stamp.to_msg(), frame_id=self.frame_id)
        self.ra_pub.publish(image(header, spectra.range_azimuth_db.astype(np.float32), '32FC1'))
        self.rd_pub.publish(image(header, spectra.range_doppler_db.astype(np.float32), '32FC1'))

        level = display_level(self.bev.project(spectra.range_azimuth_db), self.bev.valid,
                              self.dynamic_range_db)
        # Grid rows run right->left along y and columns forward along x; for the picture,
        # put forward at the top and the robot's left on the left.
        picture = (level.T[::-1, ::-1] * 255).astype(np.uint8)
        self.heat_pub.publish(image(header, picture, 'mono8'))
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
        span = max(now - then, 1e-6)
        done = s['processed'] - processed
        status = dict(fps=round((s['frames'] - frames) / span, 2), frames=s['frames'],
                      incomplete_frames=s['incomplete'], packets=self.dca.packets,
                      lost_packets=self.dca.lost_packets, processed=s['processed'],
                      skipped_by_processing=s['skipped'],
                      processing_ms=round(1e3 * (s['processing_s'] - busy) / done, 1) if done else None,
                      socket_rcvbuf=self.dca.rcvbuf, dca1000_events=self.dca.events[-5:])
        self.status_pub.publish(String(data=json.dumps(status)))
        self.last_report = (now, s['frames'], s['processed'], s['processing_s'])
        if now - self.last_frame_time > 2.0:
            self.get_logger().warn(f'no radar frames for {now - self.last_frame_time:.0f} s',
                                   throttle_duration_sec=10.0)

    def info(self, cfg_file):
        c, p = self.cfg, self.processor
        return dict(
            cfg_file=os.path.abspath(cfg_file), cfg_lines=c.lines, fpga_version=self.fpga,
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
            unverified=['sign of azimuth (angle_sign)', 'physical sign of Doppler',
                        'per-channel phase calibration'])


def main():
    from ..lifecycle import begin_cleanup, initialize
    requested = initialize()
    try:
        node = DcaDriver()
    except (RuntimeError, OSError, ValueError, serial.SerialException) as e:
        rclpy.logging.get_logger('dca1000_driver').fatal(str(e))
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
            node.get_logger().info('radar stopped')
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    if failed:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
