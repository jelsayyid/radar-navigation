#!/usr/bin/env python3
"""mmWave model depth maps from one radar's raw I/Q, for the Jetson.

Runs an exported single-radar mmWave model bundle (made by
`scripts/export_model.py` on the cluster) with nothing but numpy and
onnxruntime: no training code, no torch. Works on Python >= 3.8, e.g.
JetPack 6's Python 3.10.

Pipeline, identical to training (checked by `selftest`):

    raw I/Q frame, int16 (64 chirps, 3 TX, 4 RX, 512 IIQQ-interleaved samples)
      -> complex I/Q (64, 3, 4, 256)
      -> range FFT + Doppler FFT (fftshift), no window or padding
      -> AWR1843Boost 2x8 MIMO virtual array, elevation/azimuth FFT (fftshift)
      -> [sqrt(|S| * 1e-6), angle(S) mod 2pi]          (64, 2, 8, 256, 2)
      -> model.onnx -> occupancy logits (64 el, 128 az, 64 range)
      -> occupied where logit > 0; depth = first occupied range bin per ray

The depth map is a 64 x 128 image of radial distance in metres (NaN = no
occupied bin) over the ZED left camera's field of view: column j is azimuth
az_min + (j + 0.5) * d_az and row i is elevation el_min + (i + 0.5) * d_el,
with az = atan2(x, z) and el = atan2(y, z) (x right, y down, z forward).

Commands:

    python3 mmwave_depth.py selftest [--bundle DIR]
    python3 mmwave_depth.py bench    [--bundle DIR] [-n 50]
    python3 mmwave_depth.py session  SESSION_DIR [--bundle DIR] [--out depth.npz]
                                     [--every N] [--max-frames N] [--png DIR]

In your own capture loop:

    from mmwave_depth import MmwaveDepth
    model = MmwaveDepth("path/to/bundle")
    depth_m = model.predict(frame)
    # frame: one raw I/Q frame, unprocessed: the int16 array (64, 3, 4, 512)
    # written to <session>/radar0/iq, or the raw bytes as captured (e.g. xwr
    # capture's RadarFrame.data). Skip incomplete frames.
"""

import argparse
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


# --------------------------------------------------------------------------
# Radar signal processing (numpy port of the training preprocessing)
# --------------------------------------------------------------------------

def iq_from_iiqq(iiqq):
    """DCA1000 IIQQ int16 samples (..., 2N) -> complex64 I/Q (..., N).

    Same as `xwr.rsp.iq_from_iiqq`: each group of four int16 values holds
    two imaginary parts followed by two real parts.
    """
    iiqq = np.asarray(iiqq)
    if iiqq.dtype == np.complex64:
        return iiqq
    iq = np.empty(iiqq.shape[:-1] + (iiqq.shape[-1] // 2,), dtype=np.complex64)
    iq[..., 0::2] = 1j * iiqq[..., 0::4] + iiqq[..., 2::4]
    iq[..., 1::2] = 1j * iiqq[..., 1::4] + iiqq[..., 3::4]
    return iq


def radar_spectrum(frame, scale=1e-6):
    """One raw radar frame -> model input channels (64, 2, 8, 256, 2) float32.

    Equivalent to `xwr.rsp.numpy.AWR1843Boost(window=False)` followed by
    `xwr.nn.PhaseAngle(scale=1e-6, transform="sqrt")` with no augmentation.

    Args:
        frame: int16 (64, 3, 4, 512) raw frame, or complex64 (64, 3, 4, 256).
    """
    iq = iq_from_iiqq(frame)
    if iq.shape[1:3] != (3, 4):
        raise ValueError("expected (chirps, 3 TX, 4 RX, samples), got %s"
                         % (iq.shape,))
    # Range (samples) and Doppler (chirps) FFTs; Doppler zero in the middle.
    rd = np.fft.fft(np.fft.fft(iq, axis=3), axis=0)
    rd = np.fft.fftshift(rd, axes=0)
    # AWR1843Boost MIMO virtual array: TX2 is the elevated row.
    n_dop, _, _, n_rng = rd.shape
    mimo = np.zeros((n_dop, 2, 8, n_rng), dtype=np.complex64)
    mimo[:, 0, 2:6] = rd[:, 1]
    mimo[:, 1, 0:4] = rd[:, 0]
    mimo[:, 1, 4:8] = rd[:, 2]
    drae = np.fft.fftshift(np.fft.fft2(mimo, axes=(1, 2)), axes=(1, 2))
    drae = drae.astype(np.complex64, copy=False)
    magnitude = np.sqrt(np.abs(drae) * np.float32(scale))
    phase = np.mod(np.angle(drae), np.float32(2 * np.pi))
    return np.stack([magnitude, phase], axis=-1).astype(np.float32)


# --------------------------------------------------------------------------
# Model
# --------------------------------------------------------------------------

def _providers(ort, cache_dir, prefer):
    """Fastest available onnxruntime execution providers, in order."""
    available = ort.get_available_providers()
    chosen = []
    # TensorRT only on request: on the lab Jetson (JetPack 6.2.1, TensorRT
    # 10.3) its ONNX parser crashes ("stack smashing detected") on this
    # model's 10-D reshape, since TensorRT tensors have at most 8 dimensions.
    # So "auto" means CUDA > CPU.
    if prefer == "tensorrt" and \
            "TensorrtExecutionProvider" in available:
        os.makedirs(cache_dir, exist_ok=True)
        chosen.append(("TensorrtExecutionProvider", {
            "trt_fp16_enable": True,
            "trt_engine_cache_enable": True,
            "trt_engine_cache_path": cache_dir,
        }))
    if prefer in ("auto", "tensorrt", "cuda") and \
            "CUDAExecutionProvider" in available:
        chosen.append("CUDAExecutionProvider")
    chosen.append("CPUExecutionProvider")
    return chosen


class MmwaveDepth:
    """Exported mmWave model: one raw radar frame in, depth map out.

    Args:
        bundle: directory holding model.onnx and model.json.
        prefer: "auto" (TensorRT > CUDA > CPU), "tensorrt", "cuda" or "cpu".
        threads: CPU threads for onnxruntime (default: all available).
    """

    def __init__(self, bundle=HERE, prefer="auto", threads=None):
        import onnxruntime as ort

        self.bundle = os.path.abspath(bundle)
        with open(os.path.join(self.bundle, "model.json")) as f:
            self.meta = json.load(f)
        self.radar = self.meta["input"]["radar"]
        self.frame_shape = tuple(
            self.meta["preprocessing"]["raw_frame"]["shape"])
        grid = self.meta["grid"]
        self.n_el, self.n_az, self.n_rng = (
            grid["n_el"], grid["n_az"], grid["n_range"])
        self.range_bin_m = grid["range_bin_m"]
        d_az = (grid["az_max_rad"] - grid["az_min_rad"]) / self.n_az
        d_el = (grid["el_max_rad"] - grid["el_min_rad"]) / self.n_el
        self.azimuth = grid["az_min_rad"] + (np.arange(self.n_az) + 0.5) * d_az
        self.elevation = (
            grid["el_min_rad"] + (np.arange(self.n_el) + 0.5) * d_el)

        options = ort.SessionOptions()
        options.graph_optimization_level = (
            ort.GraphOptimizationLevel.ORT_ENABLE_ALL)
        if threads is None:
            try:
                threads = len(os.sched_getaffinity(0))
            except AttributeError:
                threads = os.cpu_count() or 1
        options.intra_op_num_threads = int(threads)
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(
            os.path.join(self.bundle, "model.onnx"), options,
            providers=_providers(
                ort, os.path.join(self.bundle, "trt_cache"), prefer))
        self.input_name = self.session.get_inputs()[0].name
        self.provider = self.session.get_providers()[0]

    def spectrum(self, frame):
        """Raw frame -> model input (1, 64, 2, 8, 256, 2).

        `frame` is one radar frame of raw DCA1000 I/Q: the int16 array
        (64, 3, 4, 512) stored in radar0/iq, or the same bytes as captured
        (e.g. `xwr` capture's `RadarFrame.data`).
        """
        if isinstance(frame, (bytes, bytearray, memoryview)):
            frame = np.frombuffer(frame, dtype=np.int16)
        frame = np.asarray(frame)
        if frame.dtype == np.int16 and frame.shape != self.frame_shape:
            frame = frame.reshape(self.frame_shape)
        return radar_spectrum(frame)[None]

    def logits(self, spectrum):
        """Model input (1, 64, 2, 8, 256, 2) -> logits (64, 128, 64)."""
        out = self.session.run(
            None, {self.input_name: np.ascontiguousarray(spectrum)})
        return out[0][0]

    @staticmethod
    def first_hit(logits):
        """Logits -> first occupied range bin per ray (0 = no hit).

        This is exactly the rule used for the training metrics
        (`argmax(logits > 0)` along range).
        """
        return np.argmax(logits > 0, axis=-1)

    def depth(self, logits):
        """Logits -> radial depth in metres (64, 128), NaN where no hit.

        Range bin 0 (closer than one bin, ~0.17 m) is skipped: the ground
        truth never marks it, and the model rarely does (~0.02% of rays).
        """
        occupied = logits[..., 1:] > 0
        first = np.argmax(occupied, axis=-1) + 1
        depth = (first + 0.5).astype(np.float32) * np.float32(self.range_bin_m)
        depth[~occupied.any(axis=-1)] = np.nan
        return depth

    def predict(self, frame, return_logits=False):
        """One raw radar frame -> depth map in metres (64, 128)."""
        logits = self.logits(self.spectrum(frame))
        depth = self.depth(logits)
        return (depth, logits) if return_logits else depth

    def points(self, depth):
        """Depth map -> (N, 3) points in the camera frame (x right, y down,
        z forward), skipping rays without a return."""
        tan_az = np.tan(self.azimuth)[None, :]
        tan_el = np.tan(self.elevation)[:, None]
        z = depth / np.sqrt(1.0 + tan_az ** 2 + tan_el ** 2)
        xyz = np.stack([z * tan_az, z * tan_el, z], axis=-1)
        return xyz[np.isfinite(depth)]


# --------------------------------------------------------------------------
# Commands
# --------------------------------------------------------------------------

def _phase_aware_diff(a, b):
    """Max abs difference; phase channels (odd) compared modulo 2pi."""
    diff = np.abs(a - b)
    phase = diff[..., 1::2]
    diff[..., 1::2] = np.minimum(phase, 2 * np.pi - phase)
    return float(diff.max())


def selftest(args):
    """Check this machine reproduces the cluster's outputs on test frames."""
    model = MmwaveDepth(args.bundle, prefer=args.prefer)
    data = np.load(os.path.join(model.bundle, "selftest.npz"))
    frames = data["iq"]
    print("model     %s (%s, %s)" % (
        model.meta["run"], model.meta["checkpoint"], model.radar))
    print("provider  %s" % model.provider)

    ok = True
    err = _phase_aware_diff(model.spectrum(frames[0]), data["spectrum0"])
    print("preprocessing  frame 0: max |diff| vs training pipeline %.2e" % err)
    ok &= err < 1e-2

    for i in range(len(frames)):
        logits = model.logits(model.spectrum(frames[i]))
        expected = data["logits"][i].astype(np.float32)
        occ = np.mean((logits > 0) == (expected > 0))
        hit = model.first_hit(logits)
        hit_ref = data["first_hit"][i]
        same = np.mean(hit == hit_ref)
        close = np.mean(np.abs(hit.astype(int) - hit_ref.astype(int)) <= 1)
        print("frame %d  %-28s  max|dlogit| %.3f  occupancy agree %.4f  "
              "depth bin same %.4f  within 1 bin %.4f" % (
                  i, str(data["session"][i])[:28],
                  float(np.abs(logits - expected).max()), occ, same, close))
        # fp16 TensorRT moves a few boundary voxels; fp32 CPU is ~exact.
        ok &= occ > 0.99 and close > 0.97
    print("SELFTEST %s" % ("PASSED" if ok else "FAILED"))
    return 0 if ok else 1


def bench(args):
    """Time preprocessing and inference."""
    model = MmwaveDepth(args.bundle, prefer=args.prefer)
    frame = np.load(os.path.join(model.bundle, "selftest.npz"))["iq"][0]
    print("provider  %s" % model.provider)
    spec = model.spectrum(frame)
    t = time.time()
    model.logits(spec)
    print("first run (includes engine build if TensorRT): %.1f s"
          % (time.time() - t))
    pre, inf = [], []
    for _ in range(args.n):
        t0 = time.time()
        spec = model.spectrum(frame)
        t1 = time.time()
        model.depth(model.logits(spec))
        t2 = time.time()
        pre.append(t1 - t0)
        inf.append(t2 - t1)
    pre_ms, inf_ms = 1e3 * np.median(pre), 1e3 * np.median(inf)
    print("median per frame: preprocessing %.1f ms, model + depth %.1f ms, "
          "total %.1f ms (%.1f Hz; radar runs at ~20 Hz)" % (
              pre_ms, inf_ms, pre_ms + inf_ms, 1e3 / (pre_ms + inf_ms)))
    return 0


def _read_radar(session, radar):
    """Memory-map a recorded radar stream: frames, timestamps, valid."""
    path = os.path.join(session, radar)
    with open(os.path.join(path, "meta.json")) as f:
        meta = json.load(f)
    shape = tuple(meta["iq"]["shape"])
    iq = np.memmap(os.path.join(path, "iq"), dtype=np.int16, mode="r")
    iq = iq.reshape((-1,) + shape)
    ts = np.fromfile(os.path.join(path, "ts"), dtype=np.float64)
    valid_file = os.path.join(path, "valid")
    if os.path.isfile(valid_file):
        valid = np.fromfile(valid_file, dtype=np.uint8).astype(bool)
    else:
        valid = np.ones(len(ts), dtype=bool)
    n = min(len(iq), len(ts), len(valid))
    return iq[:n], ts[:n], valid[:n]


def session(args):
    """Depth maps for every (n-th) complete frame of a recorded session."""
    model = MmwaveDepth(args.bundle, prefer=args.prefer)
    iq, ts, valid = _read_radar(args.session, model.radar)
    frames = np.flatnonzero(valid)[::args.every]
    if args.max_frames:
        frames = frames[:args.max_frames]
    print("%s: %d frames (%s), provider %s" % (
        args.session, len(frames), model.radar, model.provider))

    depths = np.empty((len(frames), model.n_el, model.n_az), dtype=np.float32)
    started = time.time()
    for k, f in enumerate(frames):
        depths[k] = model.predict(iq[f])
        if k % 100 == 0:
            print("  %d/%d  %.1f frames/s" % (
                k, len(frames), (k + 1) / (time.time() - started)), flush=True)
    out = args.out or os.path.basename(os.path.normpath(args.session)) + \
        "_depth.npz"
    np.savez_compressed(
        out, depth_m=depths.astype(np.float16), timestamps=ts[frames],
        frames=frames, azimuth_rad=model.azimuth,
        elevation_rad=model.elevation)
    print("wrote %s (depth_m: %s, NaN = no return)" % (out, depths.shape))

    if args.png:
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
        except ImportError:
            print("matplotlib not installed; skipping --png")
            return 0
        os.makedirs(args.png, exist_ok=True)
        vmax = model.n_rng * model.range_bin_m
        extent = np.degrees([model.azimuth[0], model.azimuth[-1],
                             model.elevation[-1], model.elevation[0]])
        for k, f in enumerate(frames):
            plt.figure(figsize=(6, 3.2))
            plt.imshow(depths[k], cmap="viridis", vmin=0, vmax=vmax,
                       extent=extent, aspect="auto")
            plt.colorbar(label="depth [m]")
            plt.xlabel("azimuth [deg]")
            plt.ylabel("elevation [deg]")
            plt.title("mmWave model depth, frame %d" % f)
            plt.tight_layout()
            plt.savefig(os.path.join(args.png, "depth_%06d.png" % f), dpi=80)
            plt.close()
        print("wrote %d PNGs to %s" % (len(frames), args.png))
    return 0


def main():
    parser = argparse.ArgumentParser(
        description=__doc__.split("\n\n")[0],
        formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    for name in ("selftest", "bench", "session"):
        p = sub.add_parser(name)
        p.add_argument("--bundle", default=HERE,
                       help="bundle directory (default: this script's)")
        p.add_argument("--prefer", default="auto",
                       choices=["auto", "tensorrt", "cuda", "cpu"])
        if name == "bench":
            p.add_argument("-n", type=int, default=50)
        if name == "session":
            p.add_argument("session", help="recorded session folder")
            p.add_argument("--out", default=None)
            p.add_argument("--every", type=int, default=1)
            p.add_argument("--max-frames", type=int, default=0)
            p.add_argument("--png", default=None)
    args = parser.parse_args()
    return {"selftest": selftest, "bench": bench,
            "session": session}[args.command](args)


if __name__ == "__main__":
    sys.exit(main())
