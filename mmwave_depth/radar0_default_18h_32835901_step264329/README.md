# mmWave model bundle: raw radar frames → depth map

This folder is a trained single-radar mmWave model exported for inference
(made by `scripts/export_model.py` in mmwave-model). It takes raw I/Q from one
horizontal radar (radar0 of the training rig) and outputs a depth map. The
camera was only used to train it. You don't need the training code or
PyTorch, only Python 3, numpy and onnxruntime.

| File | What it is |
|---|---|
| `model.onnx` | The network: radar spectrum → 3-D occupancy logits (fp32, about 120 MB). |
| `model.json` | Input format, output grid, radar profile, provenance, and export checks. |
| `radar_profile.json` | The radar's chirp and frame settings used for every training session, with the capture-card addresses and derived resolutions. |
| `radar_profile.cfg` | The same settings as the radar's command list (TI mmWave CLI, `sensorStop` … `sensorStart`). |
| `config.yaml` | The run's full training config. |
| `selftest.npz` | Raw I/Q of a few held-out test frames plus the outputs the cluster produced for them. |
| `mmwave_depth.py` | Runner: preprocessing, inference, depth readout; the `selftest`, `bench` and `session` commands. |
| `live_depth.py` | Live capture: configures the radar from `radar_profile.json` and turns its frames into depth maps. |

## 1. Copy the bundle to the Jetson

Pick one:

- **Release asset on GitHub** (keeps every model version tagged). On the
  cluster:

  ```bash
  gh release create <tag> <bundle>.tar.gz --repo SNAIL-Yale/mmwave-model \
      --title "<tag>" --notes "mmWave model bundle"
  ```

  On the Jetson, after `gh auth login`:

  ```bash
  gh release download <tag> --repo SNAIL-Yale/mmwave-model
  ```

  Release files can be up to 2 GiB each. Don't commit `model.onnx` into the
  repository itself: GitHub rejects files over 100 MB.
- **Direct copy:** `scp`/`rsync` the `.tar.gz` from the cluster to a laptop,
  then to the Jetson.

Then unpack it with `tar xzf <bundle>.tar.gz`.

## 2. Install on the Jetson Orin Nano (JetPack 6)

```bash
sudo apt install python3-pip
pip3 install numpy
# GPU build of onnxruntime for JetPack 6.1/6.2 (CUDA 12.6), from NVIDIA's
# Jetson AI Lab index; plain PyPI only has CPU builds for aarch64.
pip3 install --extra-index-url https://pypi.jetson-ai-lab.io/jp6/cu126/+simple/ onnxruntime-gpu
python3 -c "import onnxruntime as o; print(o.get_available_providers())"
```

The last line should list `TensorrtExecutionProvider` and/or
`CUDAExecutionProvider`. If the GPU build fails to install or import, that is
usually a CUDA/cuDNN version mismatch with your JetPack. Pick the subtree
matching your JetPack (`cat /etc/nv_tegra_release`). To check correctness
first, `pip3 install onnxruntime` gives a CPU-only build, which works but is
slow (seconds per frame).

Optional: `pip3 install matplotlib` for `--png` previews.

## 3. Check it works

```bash
python3 mmwave_depth.py selftest   # same outputs as on the cluster?
python3 mmwave_depth.py bench      # speed per frame
```

- `selftest` must print `SELFTEST PASSED`.
- With TensorRT the first run builds an fp16 engine. That can take several
  minutes, and the engine is cached in `trt_cache/`.
- fp16 moves a few voxels that sit right at the occupancy threshold. That is
  expected; the test allows for it.

To benchmark TensorRT on its own:

```bash
/usr/src/tensorrt/bin/trtexec --onnx=model.onnx --fp16
```

## 4. Make depth maps

From a recorded session folder, in the same layout the capture software writes
(`radar0/iq`, `radar0/ts`, `radar0/valid`, `radar0/meta.json`):

```bash
python3 mmwave_depth.py session /path/to/session --png previews/
```

This writes `<session>_depth.npz` (`depth_m`: frames × 64 × 128 in metres,
NaN = no return) plus PNG previews.

## 5. Live capture from the radar

`live_depth.py` configures the radar with the training profile, streams raw
frames from the DCA1000, and turns each complete frame into a depth map.

> **Not yet tested on hardware.** It uses the `xwr` capture library's
> documented API, and the radar commands were checked offline against the lab
> capture software. The first run on the Jetson is still the real test.

One-time setup on the Jetson:

1. **Capture library:** `pip3 install xwr` (needs Python ≥ 3.10; JetPack 6
   has 3.10). If its `pyfftw` dependency fails to build, run
   `pip3 install --no-deps xwr` and then
   `pip3 install beartype jaxtyping pyserial`. Live capture doesn't need
   pyfftw.
2. **Network:** connect the DCA1000's Ethernet port directly to the Jetson,
   and give that Jetson port the static address `192.168.33.30/24`. Find the
   port's name with `ip link` (e.g. `eth0` or `enP8p1s0`), then:

   ```bash
   sudo nmcli con add type ethernet ifname <port> con-name dca1000 \
       ipv4.method manual ipv4.addresses 192.168.33.30/24
   sudo nmcli con up dca1000
   ```

   The capture card itself is at `192.168.33.180`. These are the addresses
   radar0 used during training; see `dca_config` in `radar_profile.json`.
3. **Serial:** plug in the radar's USB. Its command port, usually
   `/dev/ttyACM0`, is found automatically. Pass `--port` if auto-detection
   fails. Add yourself to the `dialout` group if you get "permission denied".
4. **Firmware:** the radar must run the same firmware as on the lab capture
   machine, i.e. the one `xwr` expects with raw-data (LVDS) streaming.

Run:

```bash
python3 live_depth.py --frames 200 --save live_depth.npz   # or until Ctrl-C
```

Stop it with Ctrl-C, not `kill`. On exit it stops the capture card and
reboots the radar; a radar left running may need a power cycle. If inference
is slower than the radar's 20 Hz, `xwr` drops frames and logs a warning, and
each depth map is still the newest frame.

Inside your own capture loop:

```python
from mmwave_depth import MmwaveDepth
model = MmwaveDepth("path/to/bundle")
depth_m = model.predict(frame)       # (64, 128) metres
points = model.points(depth_m)       # (N, 3) x right, y down, z forward
```

`frame` is one raw I/Q frame from the radar, unprocessed. Pass either the
int16 array (64, 3, 4, 512) exactly as stored in `radar0/iq`, or the raw bytes
as captured (for example `xwr` capture's `RadarFrame.data`). `predict()` does
all the signal processing itself. Skip incomplete frames
(`complete == False`).

## 6. View depth maps in a browser

`depth_viewer.py` shows depth maps in a web page. The page has the depth
image, a top-down view of where each ray's return lies, summary numbers, and a
table view. Hovering over either view gives a ray's depth and position.

```bash
python3 depth_viewer.py live_depth.npz   # replay a saved file, including session *_depth.npz files
python3 live_depth.py --view             # live, while the radar runs
```

Then open http://localhost:8765. Over VS Code Remote-SSH the port is
forwarded to your laptop automatically, and the PORTS tab lists it. The server
listens on localhost only, unless you pass `--host 0.0.0.0` (replay) to let
other computers connect. Use `--port` (replay) or `--view PORT` (live) if 8765
is taken.

## What the model assumes

- **Same radar hardware and chirp profile as training.** That means TI
  AWR1843Boost with a DCA1000 and profile "A", the full set of values below.
  The same values are in `radar_profile.json` (`xwr_config`) and, as radar
  commands, in `radar_profile.cfg`. A different profile changes the range and
  Doppler bins, and the model will be wrong.

  | Setting | Value |
  |---|---|
  | start frequency | 77.0 GHz |
  | idle time / ADC start / ramp end / TX start | 66.0 / 5.7 / 59.0 / 1.0 µs |
  | slope | 67.75 MHz/µs (3.47 GHz swept while sampling) |
  | ADC | 256 complex samples at 5000 ksps |
  | chirps | 64 loops × 3 TX (TX0, TX1, TX2 time-multiplexed), 4 RX |
  | frame period | 49.85 ms (20.06 Hz), software trigger |
  | resulting resolution | range 0.0432 m (max 11.06 m); velocity 0.0789 m/s (max ±2.53 m/s) |

  `radar_profile.json` → `provenance` records how this was checked. Every
  training and test session used this profile, with an identical
  `radar0/radar.json`. The resolutions derived from these values equal the
  recorded ones. Training captures used the hardware trigger only to sync two
  radars and the camera; the chirps are the same.
- **Same mounting as radar0 on the training rig.** The radar must be upright
  and horizontal, facing forward. The output is in the frame of that rig's ZED
  left camera, which sits a few centimetres from radar0 and faces the same
  way.
- **Output grid.**
  - 64 elevation × 128 azimuth rays covering ±34.2° × ±50.4°.
  - Depth is radial distance in 0.173 m bins, out to about 11 m.
  - A ray counts as hit at its first range bin with logit > 0. That is the
    same rule as the training metrics, except that `depth()` skips bin 0
    (< 0.17 m), which the ground truth never marks.
- **Unsupervised rays.** The model gives almost every ray a depth, including
  rays where the camera had no depth during training. Those include sky, glare
  and anything beyond about 11 m. Such rays carried no loss in training, so
  treat depth there with caution.
