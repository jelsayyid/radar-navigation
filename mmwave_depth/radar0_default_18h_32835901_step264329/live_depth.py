#!/usr/bin/env python3
"""Live mmWave model depth maps from one radar (AWR1843Boost + DCA1000EVM).

What it does:

  1. Configures the radar with exactly the chirp profile the model was trained
     with (`radar_profile.json` in this bundle; the same commands are listed in
     `radar_profile.cfg`).
  2. Streams raw frames from the DCA1000 and drops frames if inference falls
     behind the radar's 20 Hz.
  3. Turns every complete frame into a depth map with the bundle's model.

Setup (README.md, "Live capture"):

  - `pip3 install xwr` (Python >= 3.10).
  - The Jetson's Ethernet port wired to the DCA1000 with a static
    192.168.33.30/24 address.
  - The radar's USB connected (CLI serial port, auto-detected by default).
  - The radar flashed with the same firmware as the lab capture machine.

Usage:

    python3 live_depth.py                       # until Ctrl-C
    python3 live_depth.py --frames 200 --save live_depth.npz
    python3 live_depth.py --port /dev/ttyACM0   # if auto-detect fails
    python3 live_depth.py --view                # watch at http://localhost:8765

Always stop with Ctrl-C (or --frames), never by killing the process: on exit
the script stops the capture card and reboots the radar. A radar left running
may need a power cycle.
"""

import argparse
import json
import logging
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from mmwave_depth import MmwaveDepth  # noqa: E402


def skip_calibdata_if_unsupported():
    """Let xwr configure radars running mmWave SDK 3.04 demo firmware.

    xwr ends its radar setup with `calibData 0 0 0` (neither save nor restore
    RF calibration in flash). The lab radar's SDK 3.04 firmware answers
    "'calibData' is not recognized", which xwr treats as fatal. That firmware
    never saves or restores calibration anyway, so skipping the command
    changes neither the chirps nor the raw data. Every other command still
    fails loudly.
    """
    from xwr.radar.base import XWRBase, XWRError

    send = XWRBase.send

    def send_skipping_calibdata(self, cmd, timeout=10.0):
        try:
            send(self, cmd, timeout=timeout)
        except XWRError as e:
            if not (cmd.startswith("calibData") and "not recognized" in str(e)):
                raise
            self.log.warning(
                "This firmware has no calibData command; skipped it (the "
                "error above is expected, and the chirps are unaffected).")

    XWRBase.send = send_skipping_calibdata


def main():
    parser = argparse.ArgumentParser(
        description=__doc__.split("\n\n")[0],
        formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    parser.add_argument("--bundle", default=HERE,
                        help="bundle directory (default: this script's)")
    parser.add_argument("--port", default=None,
                        help="radar CLI serial port, e.g. /dev/ttyACM0 "
                             "(default: auto-detect)")
    parser.add_argument("--sys-ip", default=None,
                        help="this computer's address on the DCA1000 link "
                             "(default: radar_profile.json, 192.168.33.30)")
    parser.add_argument("--fpga-ip", default=None,
                        help="DCA1000 address (default: radar_profile.json, "
                             "192.168.33.180)")
    parser.add_argument("--frames", type=int, default=0,
                        help="stop after this many depth maps "
                             "(default: run until Ctrl-C)")
    parser.add_argument("--save", default=None,
                        help="write all depth maps to this .npz at the end")
    parser.add_argument("--prefer", default="auto",
                        choices=["auto", "tensorrt", "cuda", "cpu"])
    parser.add_argument("--view", type=int, nargs="?", const=8765,
                        default=None, metavar="PORT",
                        help="show the depth maps live in a browser at "
                             "http://localhost:PORT (default port 8765); "
                             "see depth_viewer.py")
    args = parser.parse_args()
    logging.basicConfig(
        level=logging.INFO, format="%(asctime)s %(name)s: %(message)s")

    with open(os.path.join(args.bundle, "radar_profile.json")) as f:
        profile = json.load(f)
    radar = dict(profile["xwr_config"], port=args.port)
    capture = dict(profile["dca_config"])
    if args.sys_ip:
        capture["sys_ip"] = args.sys_ip
    if args.fpga_ip:
        capture["fpga_ip"] = args.fpga_ip

    model = MmwaveDepth(args.bundle, prefer=args.prefer)
    print("model     %s (%s), provider %s" % (
        model.meta["run"], model.meta["checkpoint"], model.provider))
    # The first TensorRT run builds (or loads) the fp16 engine; do it before
    # the radar starts, not while frames are arriving.
    t = time.time()
    model.predict(np.zeros(model.frame_shape, dtype=np.int16))
    print("warm-up   %.1f s" % (time.time() - t))

    viewer = None
    if args.view is not None:
        from depth_viewer import LiveSource, serve
        viewer = LiveSource(model)
        serve(viewer, port=args.view)

    from xwr import XWRSystem  # only live capture needs xwr
    skip_calibdata_if_unsupported()

    print("radar     profile %s: %s" % (profile["profile_name"], ", ".join(
        "%s=%s" % kv for kv in profile["xwr_config"].items())))
    system = XWRSystem(radar=radar, capture=capture, name="radar")
    depths, stamps = [], []
    started = time.time()
    try:
        # dstream drops frames (with a warning) if inference falls behind.
        for frame in system.dstream(numpy=False):
            if not frame.complete:  # zero-filled packets; never seen in training
                continue
            depth = model.predict(frame.data)
            if viewer is not None:
                viewer.publish(depth, frame.timestamp)
            depths.append(depth.astype(np.float16))
            stamps.append(frame.timestamp)
            n = len(depths)
            if n % 20 == 0:
                hit = np.isfinite(depth)
                print("%6d frames  %.1f Hz  rays with a return %.0f%%  "
                      "median depth %.2f m" % (
                          n, n / (time.time() - started), 100 * hit.mean(),
                          float(np.median(depth[hit])) if hit.any()
                          else float("nan")), flush=True)
            if args.frames and n >= args.frames:
                break
    except KeyboardInterrupt:
        pass
    finally:
        # Halts the capture card and reboots the radar (xwr's documented stop).
        system.stop()

    if args.save and depths:
        np.savez_compressed(
            args.save, depth_m=np.stack(depths), timestamps=np.array(stamps),
            azimuth_rad=model.azimuth, elevation_rad=model.elevation)
        print("wrote %s (depth_m: %d x %d x %d, NaN = no return)" % (
            args.save, len(depths), model.n_el, model.n_az))
    return 0


if __name__ == "__main__":
    sys.exit(main())
