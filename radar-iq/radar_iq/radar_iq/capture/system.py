"""One raw-capture session: AWR1843BOOST configured over USB, frames received from the DCA1000.

This is the only interface the rest of the project uses for capture:

    with RawRadar() as radar:                  # configures both boards and starts the radar
        for frame in radar.frames():
            iq = frame.iq()                    # complex64, (chirp, rx, sample)

Start-up order matters: the DCA1000 is armed before the radar starts, so the stream begins
exactly at frame 0, chirp 0 and the packet byte counts line up with frame boundaries.
"""
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .dca1000 import DCA1000, DCA_IP, HOST_IP, RadarConfig
from .radar_cli import RadarCli, find_cli_port

DEFAULT_CFG = Path(__file__).resolve().parent / 'configs' / 'awr1843_raw.cfg'


@dataclass
class RawFrame:
    index: int            # frame number since the radar started
    data: bytes           # DCA1000 bytes of the frame (zeros where packets were lost)
    lost_bytes: int       # 0 for a complete frame
    host_time: float      # time.time() when the frame's last packet arrived
    cfg: RadarConfig

    @property
    def complete(self):
        return self.lost_bytes == 0

    def iq_pairs(self):
        """int16 (samples, 2) of [I, Q], samples ordered chirp, rx, sample."""
        w = np.frombuffer(self.data, dtype='<i2').reshape(-1, 4)
        first, second = w[:, 0:2].reshape(-1), w[:, 2:4].reshape(-1)
        i, q = (second, first) if self.cfg.q_first else (first, second)
        pairs = np.empty((i.size, 2), np.int16)
        pairs[:, 0], pairs[:, 1] = i, q
        return pairs

    def iq(self):
        """complex64 (chirp, rx, sample). Chirps run loop after loop in the .cfg's TX order."""
        p = self.iq_pairs()
        out = np.empty(len(p), np.complex64)
        out.real, out.imag = p[:, 0], p[:, 1]
        return out.reshape(self.cfg.n_chirps, self.cfg.n_rx, self.cfg.n_samples)


class RawRadar:
    def __init__(self, cfg_path=DEFAULT_CFG, cli_port=None, host_ip=HOST_IP, dca_ip=DCA_IP,
                 rcvbuf=32 << 20):
        self.cfg = RadarConfig(str(cfg_path))
        if not self.cfg.raw_lvds:
            raise ValueError(f'{cfg_path}: needs "lvdsStreamCfg -1 0 1 0" to stream raw ADC data')
        self.cli_port = cli_port or find_cli_port()
        self.host_ip, self.dca_ip, self.rcvbuf_request = host_ip, dca_ip, rcvbuf
        self.cli = self.dca = None
        self.fpga_version = None

    @property
    def rcvbuf(self):
        """UDP receive buffer actually granted by the kernel (capped by net.core.rmem_max)."""
        return self.dca.rcvbuf if self.dca else None

    @property
    def stats(self):
        d = self.dca
        return dict(packets=d.packets, lost_packets=d.lost_packets, dca1000_events=list(d.events),
                    byte_count_mode=d.byte_count_mode, socket_rcvbuf=d.rcvbuf) if d else {}

    def start(self):
        """Configure the DCA1000 and the radar, then start the radar. Cleans up on failure."""
        try:
            self.cli = RadarCli(self.cli_port)
            self.dca = DCA1000(self.host_ip, self.dca_ip, self.rcvbuf_request)
            self.dca.connect()
            major, minor, _ = self.dca.fpga_version()
            self.fpga_version = f'{major}.{minor}'
            self.dca.stop_record()                # in case an earlier run was interrupted
            self.dca.configure_fpga(lvds_lanes=2)
            self.dca.configure_packets()
            self.cli.configure([l for l in self.cfg.lines if l.split()[0] != 'sensorStart'])
            self.dca.drain()
            self.dca.start_record()
            self.cli.configure(['sensorStart'])
        except BaseException:
            self.stop()
            raise
        return self

    def frames(self, timeout=1.0, first_timeout=10.0):
        """Yield RawFrame for each radar frame, in order, until stopped.

        Raises TimeoutError when no packet arrives for `timeout` s (`first_timeout` at start).
        """
        for f in self.dca.frames(self.cfg.frame_bytes, timeout, first_timeout):
            yield RawFrame(f.index, bytes(f.data), f.lost_bytes, time.time(), self.cfg)

    def stop_sensor(self):
        """Stop chirping only. A thread reading frames() then times out within `timeout`."""
        if self.cli is not None:
            try:
                self.cli.command('sensorStop')
            except OSError:
                pass

    def stop(self):
        """Stop the radar and the DCA1000 recording and release both. Safe to call twice."""
        self.stop_sensor()
        if self.dca is not None:
            self.dca.stop_record()
            self.dca.close()
        if self.cli is not None:
            self.cli.close()
        self.cli = self.dca = None

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc):
        self.stop()
