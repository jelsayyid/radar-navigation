# radar-iq

Radar perception for a TurtleBot3 Waffle Pi from **raw I/Q**: a TI AWR1843BOOST streams its
ADC samples through a DCA1000EVM to the Jetson, and all signal processing runs on the Jetson.
The radar's on-chip point cloud is not used anywhere in this repository.

Goal: a non-learned radar navigation baseline (FFT processing, CFAR detection, point cloud and
LaserScan, Nav2 obstacle avoidance on wheel odometry), then SLAM and learned models such as GRT.

```text
AWR1843BOOST ──60-pin ribbon──► DCA1000EVM ──Ethernet (UDP)──► Jetson
     └────────── USB, XDS110 command port (radar settings) ──────►┘
```

## Layout

| Path | What it is | Depends on |
| --- | --- | --- |
| `radar_iq/radar_iq/capture/` | Capture: radar CLI, DCA1000 protocol, frame reassembly, `RawRadar`, `radar-iq-record` | numpy, pyserial |
| `radar_iq/radar_iq/dsp/` | Signal processing: range/Doppler/azimuth FFTs, TDM correction, detection (radar points), bird's-eye view | numpy |
| `radar_iq_ros/` | ROS 2 nodes `radar_iq_driver` and `radar_iq_viewer` (browser), and `radar.launch.py` | `radar_iq`, ROS 2 Humble |
| `docs/STREAMING.md` | Topics, processing, measurements, what is unverified | |

`radar_iq` has no ROS imports, so capture and processing run and test on any Linux machine.
Capture and processing are separate: `dsp` takes complex I/Q `(chirp, rx, sample)` and knows
nothing about the DCA1000. Code outside `capture` uses only `RawRadar` / `RawFrame`, so the
capture backend can be replaced without touching the rest (for example by
[xwr](https://radarml.github.io/xwr/)).

## Hardware setup (once)

- **Wiring.** DCA1000 on the radar's 60-pin connector; its Ethernet port to the Jetson's; the
  radar's USB to the Jetson. The DCA1000's own USB is not used.
- **Power.** Both boards need 5 V. The DCA1000 switch selects `DC_JACK_5V_IN` (own supply) or
  `RADAR_5V_IN`; if the radar LEDs blink on the shared supply, give the DCA1000 its own.
- **DCA1000 DIP switch SW2 position 5 on `SW_CONFIG`.**
- **Radar firmware:** mmWave SDK 3.x out-of-box demo (the profile is sent as its CLI lines).
- **Jetson network.** The DCA1000 is at `192.168.33.180` and talks only to `192.168.33.30`:

  ```bash
  sudo nmcli connection add type ethernet ifname enP8p1s0 con-name dca1000 \
    ipv4.method manual ipv4.addresses 192.168.33.30/24 ipv4.never-default yes \
    ipv6.method ignore connection.autoconnect-priority 10
  sudo nmcli connection up dca1000
  ```

- **UDP receive buffer**, so a frame's packet burst is not dropped:

  ```bash
  echo 'net.core.rmem_max=33554432' | sudo tee /etc/sysctl.d/90-dca1000.conf
  sudo sysctl -w net.core.rmem_max=33554432
  ```

- Your user in the `dialout` group for the radar's serial port.

Check: `python3 -m radar_iq.capture.dca1000 info` prints the DCA1000's FPGA version (it does
not answer ping).

## Build

```bash
source /opt/ros/humble/setup.bash
cd ~/radar_iq_ws && colcon build --symlink-install
source install/setup.bash
```

Without ROS: `pip install -e radar_iq`.

## Use

Record to files (`*_iq.npy` complex64 `(frame, chirp, rx, sample)`, `*_raw.bin`, `*_meta.json`):

```bash
ros2 run radar_iq radar-iq-record --frames 100 --out ~/captures
```

Stream into ROS 2 (raw frames, spectra, radar points and a heatmap at 10 Hz; Ctrl+C stops
the radar), with the browser viewer:

```bash
ros2 launch radar_iq_ros radar.launch.py viewer:=true
```

Open http://localhost:8765 (VS Code Remote-SSH forwards the port; from plain ssh use
`ssh -L 8765:localhost:8765 <user>@<jetson>`). The viewer only subscribes, so it can also be
started on its own next to a running driver: `ros2 run radar_iq_ros radar_iq_viewer`.

From Python:

```python
from radar_iq.capture import RawRadar
from radar_iq.dsp import CfarDetector, RadarProcessor

with RawRadar() as radar:
    proc = RadarProcessor(radar.cfg)
    detector = CfarDetector(proc)
    for frame in radar.frames():
        spectra = proc.process(frame.iq())     # range_azimuth_db, range_doppler_db, ...
        points = detector.detect(spectra)      # x, y, z, velocity, snr, noise (radar frame)
```

Only one program can use the radar at a time.

## Radar profile

`radar_iq/radar_iq/capture/configs/awr1843_raw.cfg`: 16 loops × (TX0, TX2, TX1) × 4 RX ×
256 samples, 10 frames/s; 4.36 cm range bins to 11.2 m, 8.1 cm/s Doppler bins to ±0.65 m/s.
Pass another profile with `--cfg` / `cfg_file:=`; it must keep `lvdsStreamCfg -1 0 1 0`.

## Tests

```bash
cd radar_iq && python3 -m unittest discover -s tests -v
```

Synthetic targets check range, angle, moving-target Doppler and TDM correction, calibration,
bird's-eye placement and detection (position, sidelobe gate, field of view, noise-only
frames); loopback UDP checks frame reassembly with a lost packet.

## Status

Working on hardware (2026-11-11): capture and ROS streaming at 10 Hz with no packet loss.
Not yet verified: left/right sign of azimuth, Doppler sign, channel calibration (a +20–30°
phase offset between the TX0 and TX2 antenna groups was measured). See
[docs/STREAMING.md](docs/STREAMING.md).

Radar points (`/radar/points`) and the browser viewer: tested offline and on recorded frames
(about 17 points per frame indoors), not yet on the live radar.

Next: corner-reflector calibration and left/right check (with the viewer) → retune detection
→ `/radar/scan` (LaserScan) → base frames and Nav2 with wheel odometry.

Capture code originates from `radar-bot-navigation/dca1000_capture` (commit 332daf9).
