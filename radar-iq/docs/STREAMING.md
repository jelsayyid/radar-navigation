# Raw I/Q streaming in ROS 2

`radar_iq_driver` streams the AWR1843BOOST's raw ADC samples (complex I/Q) live into ROS 2
and computes range, Doppler and azimuth spectra on the Jetson. It does not use the radar's
on-chip point cloud. It is the first stage of the non-learned radar navigation baseline:
detection (CFAR), the point cloud and the LaserScan for Nav2 build on these spectra.

```text
AWR1843BOOST ──60-pin ribbon──► DCA1000EVM ──Ethernet (UDP)──► radar_iq_driver ──► ROS topics
     └────────── USB, XDS110 command port (radar settings) ──────────►┘
```

## Before you start

See the hardware setup in the [README](../README.md). In short:

- DCA1000 on the radar's 60-pin connector, its Ethernet port to the Jetson, both boards on
  5 V, DCA1000 SW2 position 5 on `SW_CONFIG`.
- The Jetson's wired port at `192.168.33.30/24` (`nmcli connection up dca1000`). The DCA1000
  is at `192.168.33.180`; it does not answer ping. Check it with
  `python3 -m radar_iq.capture.dca1000 info`.
- A large UDP receive buffer. The driver warns when it is under 4 frames. To set it
  permanently:

  ```bash
  echo 'net.core.rmem_max=33554432' | sudo tee /etc/sysctl.d/90-dca1000.conf
  sudo sysctl -w net.core.rmem_max=33554432
  ```

- Nothing else using the radar's command port (`radar-iq-record`, the older
  `radar_navigation` drivers and viewer, `capture_raw.py`).

## Start and stop

```bash
source ~/radar_iq_ws/install/setup.bash
ros2 launch radar_iq_ros radar.launch.py
```

Ctrl+C sends `sensorStop` to the radar and stops the DCA1000 recording. The launch also
publishes the measured mount `base_footprint -> radar_link` from `radar_iq_ros/config/radar_mount.yaml`;
pass `radar_tf:=false` when another launch already publishes it. Other arguments:
`cfg_file`, `cli_port` (default: found automatically), `publish_raw` (default `true`) and
`angle_sign` (default `1`, see below). No motor, base, perception or control node is started.

## Topics

All messages use frame `radar_link`.

| Topic | Type | Content |
| --- | --- | --- |
| `radar/raw_iq` | `sensor_msgs/Image`, `16SC2` | Every complete frame: int16 I and Q. Row = chirp × 4 + RX, column = sample. Chirps run loop after loop in the .cfg's TX order (TX0, TX2, TX1). |
| `radar/dca_info` | `std_msgs/String` (JSON, transient local) | Frame layout, radar settings, bin sizes and the axis values of the spectra |
| `radar/range_azimuth` | `sensor_msgs/Image`, `32FC1` | Power in dB, summed over Doppler. Rows: range bins (4.36 cm). Columns: 64 angle bins, uniform in sin(angle). |
| `radar/range_doppler` | `sensor_msgs/Image`, `32FC1` | Power in dB, summed over all 12 virtual channels. Columns: 16 Doppler bins (8.1 cm/s). |
| `radar/heatmap` | `sensor_msgs/Image`, `mono8` | Bird's-eye view of `range_azimuth`: forward up, 5 cm pixels, ±60°, 0.25–8 m |
| `radar/heatmap_grid` | `nav_msgs/OccupancyGrid` | The same view placed in `radar_link`, for RViz. **Display only**: values are scaled signal strength, not occupancy. |
| `radar/points` | `sensor_msgs/PointCloud2` | Detections (see Processing), float32 `x, y, z, velocity, snr, noise`. z is 0 (no elevation yet); `velocity` is radial, from the strongest Doppler bin; `snr` is dB above the noise floor. |
| `radar/dca_status` | `std_msgs/String` (JSON, 1 Hz) | Frame rate, frames, incomplete frames, packets, lost packets, processing time, socket buffer, DCA1000 events |

Frames with lost packets are counted and not published. Processing always takes the newest
frame; `radar/raw_iq` still carries every complete frame, so it is the topic to record:

```bash
ros2 bag record /radar/raw_iq /radar/dca_info /radar/dca_status /tf /tf_static /odom
```

## Viewing

- Browser viewer: `ros2 launch radar_iq_ros radar.launch.py viewer:=true`, or
  `ros2 run radar_iq_ros radar_iq_viewer` next to a running driver, then http://localhost:8765
  (`-p port:=...` to change it; it binds to localhost only unless `-p host:=0.0.0.0`). Top view
  of `range_azimuth` with `radar/points` on top, hover readouts (range, angle, x/y, dB, SNR),
  a detections table, pause (Space) and scroll to zoom. It only subscribes; it never opens
  the radar.
- `ros2 run rqt_image_view rqt_image_view /radar/heatmap`
- RViz: add a **Map** display on `/radar/heatmap_grid` with color scheme `costmap`, fixed frame
  `radar_link` (or `base_footprint`). This overlays the heatmap on TF, a LiDAR scan or a costmap.
- `ros2 topic echo /radar/dca_status`

Brightness is relative: the median cell is black and 35 dB above it is white
(`dynamic_range_db`). Returns spread over about 20° of angle: that is the resolution of an
8-antenna array with a taper, not a fault. Strong returns therefore draw arcs.

## Processing

Per frame (`radar_iq/radar_iq/dsp/processing.py`, NumPy only, no ROS):

1. Reshape to (16 loops, 3 TX, 4 RX, 256 samples), remove the ADC DC offset.
2. Range FFT with a Hann taper; keep 0–8 m.
3. Doppler FFT over the 16 loops with a Hann taper.
4. TDM correction: each TX fires a third of a loop after the previous one, so a moving target
   adds a Doppler-dependent phase per TX; it is removed per Doppler bin.
5. Per-channel calibration (identity until measured).
6. Azimuth FFT over the 8 horizontal virtual antennas (TX0 then TX2, half-wavelength apart),
   Hann taper, zero-padded to 64 bins; power summed over Doppler.

7. Detection (`radar_iq/radar_iq/dsp/detection.py`) on the range-azimuth map. A cell is a
   radar point when it is at least `floor_db` above its angle column's noise floor (25th
   percentile over range), at least `cfar_db` above an OS-CFAR level along range, a local
   maximum, within `sidelobe_db` of the strongest return at its range, inside the field of
   view and beyond `min_range`. Range and angle are refined between bins. Indoors almost
   every range bin holds some return, so range CFAR alone (the usual automotive choice) kept
   only 1-8 of the visible objects; the noise-floor test is what detects them.

Driver parameters: `max_range` (8.0), `min_range` (0.25), `angle_bins` (64), `fov_deg` (60),
`bev_resolution` (0.05), `dynamic_range_db` (35), `time_offset` (0), `host_ip`, `dca_ip`.

Detection parameters, changeable while running (`ros2 param set /radar_iq_driver floor_db
25.0`; give doubles with a decimal point): `floor_db` (20), `cfar_db` (3), `sidelobe_db`
(25), `cfar_guard` (2), `cfar_train` (8), `cfar_rank` (0.75), `floor_percentile` (25),
`max_points` (256). The defaults gave about 18 points per frame on a 50-frame indoor capture,
99 % of them within 10 cm of a point in the next frame. They must be retuned after channel
calibration, which lowers the sidelobes (the arcs).

## Not yet verified

- **Left/right (`angle_sign`).** Whether +angle is the radar's left depends on the board's
  antenna order. Check with a corner reflector at a known side; flip with `angle_sign:=-1`.
- **Doppler sign** (approaching vs. receding). Not used yet.
- **Channel calibration.** On the 2026-11-09 capture, the TX0 and TX2 antenna groups agree on
  target angles, but the phase between them is off by about +20–30° for most targets. A
  corner-reflector calibration will remove it and sharpen the beam.
- **Timestamps** are host arrival times of each frame's last packet; the DCA1000 stream has no
  hardware time. `time_offset` can subtract a measured delay.

## Measured on 2026-11-11 (stationary, isolated ROS domain, previous package layout)

All topics 10.00 Hz for 10 s; 13638 packets, 0 lost, 0 incomplete frames with the default
416 KB socket buffer; processing 45.7 ms per frame (Python/NumPy on the Orin Nano CPU),
under half the 100 ms frame period. Ctrl+C stopped the radar and DCA1000 cleanly. The
mount TF read back (0.150, 0.060, 0.190) m. Larger frames (32–64 loops) will need faster
processing (single precision, multi-threaded or GPU FFTs).

Repeated with this repository's `radar_iq_driver`: all topics 10.00 Hz, 13638 packets, 0 lost,
45.0 ms processing, clean shutdown. `radar-iq-record`: 20 frames, 10.0 fps, 2701 packets, 0 lost.
