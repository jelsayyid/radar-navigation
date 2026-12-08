"""Record raw ADC (I/Q) frames to files, without ROS.

    radar-iq-record --frames 100                   # 10 s with the default profile
    radar-iq-record --frames 300 --cfg my.cfg --out ~/captures

Writes, named after the start time (same formats as radar-bot-navigation's capture_raw.py):
    *_raw.bin    the DCA1000 byte stream, frame after frame (the format TI's tools record)
    *_iq.npy     complex64 (frame, chirp, rx, sample); chirps run loop after loop in the .cfg's
                 TX order, so iq.reshape(frames, loops, chirps_per_loop, rx, samples) splits TXs
    *_meta.json  radar settings, packet statistics, lost bytes and arrival time of every frame
"""
import argparse
import json
import os
import sys
from datetime import datetime

import numpy as np

from .system import DEFAULT_CFG, RawFrame, RawRadar


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--cfg', default=str(DEFAULT_CFG), help='radar profile with "lvdsStreamCfg -1 0 1 0"')
    ap.add_argument('--frames', type=int, default=20, help='frames to record (default 20)')
    ap.add_argument('--out', default='captures', help='output folder (default ./captures)')
    ap.add_argument('--cli-port', help='radar command port (default: found by USB identity)')
    args = ap.parse_args(argv)

    radar = RawRadar(args.cfg, args.cli_port)
    cfg = radar.cfg
    print('radar profile:', cfg.summary())
    os.makedirs(args.out, exist_ok=True)
    stamp = datetime.now()
    base = os.path.join(args.out, stamp.strftime('%Y%m%d_%H%M%S'))
    lost, arrival = [], []
    try:
        with open(base + '_raw.bin', 'wb') as raw_file, radar:
            if radar.rcvbuf < 4 * cfg.frame_bytes:
                print(f'warning: UDP receive buffer is only {radar.rcvbuf >> 10} KB; raise it with: '
                      'sudo sysctl -w net.core.rmem_max=33554432')
            print(f'DCA1000 FPGA {radar.fpga_version}; recording ...')
            try:
                for frame in radar.frames():
                    raw_file.write(frame.data)
                    lost.append(frame.lost_bytes)
                    arrival.append(frame.host_time)
                    if frame.lost_bytes:
                        print(f'  frame {frame.index}: {frame.lost_bytes} bytes lost')
                    if len(lost) % 10 == 0 or len(lost) == args.frames:
                        print(f'  {len(lost)}/{args.frames} frames')
                    if len(lost) == args.frames:
                        break
            except KeyboardInterrupt:
                print(f'interrupted: keeping the {len(lost)} frames recorded so far')
            stats = radar.stats
    except TimeoutError as e:
        sys.exit(f'{e}. The DCA1000 got no radar data: check the 60-pin ribbon cable, '
                 'the radar power and the DCA1000 DIP switches.')
    n = len(lost)
    if not n:
        sys.exit('no frames recorded')

    raw = np.memmap(base + '_raw.bin', dtype=np.uint8, mode='r')
    iq = np.lib.format.open_memmap(base + '_iq.npy', mode='w+', dtype=np.complex64,
                                   shape=(n, cfg.n_chirps, cfg.n_rx, cfg.n_samples))
    for k in range(n):
        iq[k] = RawFrame(k, raw[k * cfg.frame_bytes:(k + 1) * cfg.frame_bytes].tobytes(), 0, 0., cfg).iq()
    iq.flush()
    meta = dict(captured_at=stamp.isoformat(timespec='seconds'), cfg_file=os.path.abspath(args.cfg),
                cfg_lines=cfg.lines, iq_shape=list(iq.shape), iq_axes=['frame', 'chirp', 'rx', 'sample'],
                n_loops=cfg.n_loops, chirps_per_loop=cfg.chirps_per_loop, chirp_tx_masks=cfg.chirp_tx_masks,
                start_ghz=cfg.start_ghz, slope_mhz_us=cfg.slope_mhz_us, sample_rate_ksps=cfg.sample_rate_ksps,
                idle_us=cfg.idle_us, adc_start_us=cfg.adc_start_us, ramp_end_us=cfg.ramp_end_us,
                frame_period_ms=cfg.frame_period_ms, range_bin_m=cfg.range_bin_m,
                raw_word_order='Q0 Q1 I0 I1' if cfg.q_first else 'I0 I1 Q0 Q1',
                fpga_version=radar.fpga_version, lost_bytes_per_frame=lost,
                frame_arrival_s=[round(t - arrival[0], 4) for t in arrival], **stats)
    with open(base + '_meta.json', 'w') as f:
        json.dump(meta, f, indent=1)
    span = arrival[-1] - arrival[0]
    print(f'\n{n} frames ({(n - 1) / span if n > 1 and span > 0 else float("nan"):.1f} frames/s), '
          f'{stats["packets"]} packets, {stats["lost_packets"]} lost, '
          f'{sum(1 for b in lost if b)} frames with missing data')
    print(f'saved {base}_iq.npy  shape {tuple(iq.shape)}, {base}_raw.bin, {base}_meta.json')


if __name__ == '__main__':
    main()
