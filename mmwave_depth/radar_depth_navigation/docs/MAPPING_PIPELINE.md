# Radar depth mapping: from raw radar data to the occupancy map

A self-contained specification of how the odometry-only radar maps (the left panels of
`analysis/maps.png` and the map-building animations) are produced, from the radar's raw data stream
to the finished occupancy grid. It is written so that the pipeline can be re-implemented, or
simulated, without the code. Every constant below was read from the code, the model bundle or the
recordings on 2026-11-21.

Contents:
1. [What the map is (and is not)](#1-what-the-map-is-and-is-not)
2. [Pipeline at a glance](#2-pipeline-at-a-glance)
3. [Coordinate frames](#3-coordinate-frames)
4. [Stage 1: radar acquisition](#4-stage-1-radar-acquisition)
5. [Stage 2: signal processing (model input)](#5-stage-2-signal-processing-model-input)
6. [Stage 3: the network and the depth rule](#6-stage-3-the-network-and-the-depth-rule)
7. [Stage 4: depth map to 3D points](#7-stage-4-depth-map-to-3d-points)
8. [Stage 5: obstacle filter](#8-stage-5-obstacle-filter)
9. [Stage 6: planar laser scan](#9-stage-6-planar-laser-scan)
10. [Stage 7: odometry (wheels + IMU)](#10-stage-7-odometry-wheels--imu)
11. [Stage 8: occupancy mapping](#11-stage-8-occupancy-mapping)
12. [Timing and synchronization](#12-timing-and-synchronization)
13. [End-to-end pseudocode](#13-end-to-end-pseudocode)
14. [All parameters in one table](#14-all-parameters-in-one-table)
15. [Reference numbers to check a re-implementation](#15-reference-numbers-to-check-a-re-implementation)
16. [Simulating the sensor without the radar or the network](#16-simulating-the-sensor-without-the-radar-or-the-network)
17. [Rendering conventions (figures and animation)](#17-rendering-conventions-figures-and-animation)
18. [Known limitations](#18-known-limitations)

---

## 1. What the map is (and is not)

The map is **occupancy-grid mapping with known poses**. The robot's pose comes only from odometry:
wheel travel combined with the IMU's heading (dead reckoning). Each radar scan is inserted into a 2D
grid at the pose odometry gives for the moment the scan was captured. The radar never corrects the
pose.

It is therefore **not SLAM**. There is no scan matching against the map, no loop closure, and
odometry drift goes into the map unchanged. A SLAM variant (slam_toolbox with scan matching and
loop closure) was run on the same data and was worse than odometry. It is not described here,
beyond a note in section 11.4.

The map is a 2D horizontal slice. Its cells are 5 cm squares in the plane of the floor, and it holds
obstacles between **0.15 m and 1.0 m above the floor**, as seen by a learned depth model running on
one single-chip radar.

## 2. Pipeline at a glance

```
AWR1843BOOST radar (77 GHz, 3 TX x 4 RX, TDM-MIMO)     20.06 frames/s, raw ADC
   |  LVDS -> DCA1000EVM -> UDP (192.168.33.180 -> 192.168.33.30:4098)
   v
Stage 1  capture: assemble frames, drop incomplete ones, keep only the NEWEST complete frame;
         stamp = host clock at the frame's first UDP packet
   v                                                     ~4-5 frames/s actually processed
Stage 2  signal processing: range FFT, Doppler FFT, 2x8 virtual array, angle FFT,
         [sqrt(|S|*1e-6), angle mod 2pi]                  -> tensor (64, 2, 8, 256, 2)
   v
Stage 3  network (ONNX, CUDA, ~220 ms): occupancy logits (64 elev, 128 azim, 64 range)
         depth = centre of the first range bin (>= 1) with logit > 0; none -> NaN
   v                                                     depth map 64 x 128, radial metres
Stage 4  rays: each pixel -> 3D point in radar_link
   v
Stage 5  obstacle filter in base_footprint: drop floor (< 0.15 m), overhead (> 1.0 m), far (> 8 m),
         robot body, near zone (< 0.45 m from the radar); +0.15 m range calibration
   v
Stage 6  planar scan: per azimuth column, the nearest kept point -> 128-beam LaserScan, +-50 deg
   v
Stage 7  odometry, 20 Hz: wheel travel x IMU heading -> pose of base_footprint in odom
   v
Stage 8  mapping: scan placed at the odometry pose at its capture time; ray-traced into a 5 cm
         count grid; cell state from pass/hit counts                -> occupancy map (odom frame)
```

Latency from radar capture to the scan: about 0.30 s (model ~0.22 s plus transfer and queueing).

## 3. Coordinate frames

All frames are right-handed. Angles are counter-clockwise positive about +z (up).

| Frame | Definition |
| --- | --- |
| `odom` (= map frame) | Fixed. Origin and axes are the robot's `base_footprint` at the moment odometry started: x = initial forward, y = initial left, z = up. The maps are drawn in this frame. |
| `base_footprint` | Robot body. Origin on the floor midway between the drive wheels; x forward, y left, z up. |
| `radar_link` | Radar antenna centre. x out of the antennas (the view direction), y left, z up. |
| camera frame (model grid only) | The training camera's frame: x right, y down, z forward. Only used to define the ray angles (section 7). |

Static transforms, as recorded:

| Parent -> child | Translation (m) | Rotation |
| --- | --- | --- |
| `base_footprint` -> `radar_link` | (0.100, 0.070, 0.190) | identity: level, facing robot forward |
| `odom` -> `native_odom`, `native_base_footprint` -> `base_footprint` | 0 | identity (bookkeeping frames of the driver; ignore) |

The radar is 0.10 m ahead of the wheel axle, 0.07 m left of centre, and 0.19 m above the floor.
Because it is level, its xy-plane is parallel to the floor, which the planar scan (Stage 6) relies on.

Robot outline in `base_footprint` (used to ignore returns from the robot itself):
x from -0.20 to +0.11 m, y from -0.16 to +0.16 m.

## 4. Stage 1: radar acquisition

**Hardware.** TI AWR1843BOOST radar (mmWave SDK 03.04.00.03 demo firmware, configured over its
command UART) streaming raw ADC samples through a DCA1000EVM capture board over gigabit Ethernet
(UDP).

**Chirp profile.** This is the profile the model was trained with. Any other profile changes the
bins, and the model output becomes wrong.

| Setting | Value |
| --- | --- |
| Start frequency | 77.0 GHz |
| Frequency slope | 67.75 MHz/us |
| ADC samples per chirp | 256 complex, 16-bit |
| ADC sample rate | 5000 ksps |
| Idle time / ramp end time | 66.0 us / 59.0 us |
| ADC start time / TX start time | 5.7 us / 1.0 us |
| TX | 3 transmitters, time-multiplexed: one chirp per TX, in order TX0, TX1, TX2 (one "loop") |
| RX | 4 receivers |
| Loops per frame | 64 (so 192 chirps) |
| Frame period | 49.85 ms (20.06 frames/s), software-triggered free run |

Derived: sweep bandwidth 3468.8 MHz; range resolution 0.04321 m; maximum range
256 x 0.04321 = 11.06 m; chirp cycle 375 us per loop; Doppler resolution 0.0789 m/s; maximum
radial velocity +-2.53 m/s.

**Raw frame format.** 786,432 bytes = int16 array of shape (64 loops, 3 TX, 4 RX, 512). The last
axis holds 256 complex samples in "IIQQ" order: for each pair of samples, two imaginary parts,
then two real parts. Converting to complex for sample n (Python-style slices over the last axis):

```
iq[2m]   = 1j * raw[4m]     + raw[4m + 2]
iq[2m+1] = 1j * raw[4m + 1] + raw[4m + 3]        m = 0 .. 127   ->  iq: complex64 (64, 3, 4, 256)
```

**Capture policy.**
- A frame with lost UDP packets ("incomplete", zero-filled) is **dropped**; the model never saw
  such frames in training.
- The radar produces 20 frames/s but the network takes ~0.22 s per frame. Capture keeps a single
  slot holding the **newest** complete frame. When inference finishes, it takes whatever frame is in
  the slot; older frames are discarded ("skipped"). The depth rate is therefore about 4-5 Hz, and
  the frames processed are not evenly spaced.
- **Timestamp** of a frame = host (computer) clock at the arrival of its first UDP packet. This
  stamp travels with every product of the frame (depth map, points, scan). It is the *capture
  time*, not the publish time.

## 5. Stage 2: signal processing (model input)

From the complex frame `iq` (64 loops, 3 TX, 4 RX, 256 samples):

1. **Range FFT** over samples (axis 3), length 256, **no window, no zero padding**.
2. **Doppler FFT** over loops (axis 0), length 64, no window. Then `fftshift` along the Doppler
   axis, so zero velocity is at index 32.
   Result `rd`: (64 Doppler, 3 TX, 4 RX, 256 range).
3. **Virtual array** (AWR1843BOOST: TX1 is the elevated transmitter). Build
   `mimo` = zeros (64, 2 rows, 8 columns, 256), complex:
   ```
   mimo[:, 0, 2:6] = rd[:, 1, :]     # TX1 (elevated): elevation row 0, azimuth columns 2..5
   mimo[:, 1, 0:4] = rd[:, 0, :]     # TX0: elevation row 1, azimuth columns 0..3
   mimo[:, 1, 4:8] = rd[:, 2, :]     # TX2: elevation row 1, azimuth columns 4..7
   ```
   where the third index runs over the 4 RX in order.
4. **Angle FFT**: 2D FFT over (rows, columns) = axes (1, 2), sizes 2 x 8, no padding, then
   `fftshift` over both axes. Result `S`: (64 Doppler, 2 elevation, 8 azimuth, 256 range).
5. **Representation**: two channels,
   ```
   magnitude = sqrt(|S| * 1e-6)
   phase     = angle(S) mod 2*pi          (in [0, 2*pi))
   ```
   stacked last: float32 tensor (64, 2, 8, 256, 2), with a batch axis added in front:
   **(1, 64, 2, 8, 256, 2)**, axis order (batch, Doppler, elevation, azimuth, range, channel).

No calibration, windowing, CFAR or clutter removal is applied. During mapping drives, two optional
corrections (ego-Doppler compensation and a near-range Doppler notch) were **off**.

## 6. Stage 3: the network and the depth rule

**Network.** A trained network exported to ONNX (`model.onnx` in the model bundle
`radar0_default_18h_32835901_step264329`; trained with a camera's depth as supervision, then run on
radar alone). It runs in onnxruntime with the CUDA provider on a Jetson Orin Nano, at about
0.21-0.23 s per frame. Treat it as a fixed function:

```
input  "spectrum"          float32 (1, 64, 2, 8, 256, 2)
output "occupancy_logits"  float32 (1, 64, 128, 64)     axes (batch, elevation, azimuth, range)
```

A logit > 0 means "this range cell along this ray is occupied".

**Model grid.**
- 64 elevation rows x 128 azimuth columns x 64 range bins.
- Range bin size **b = 0.1728508 m** (= 4 radar range bins), covering 64 x b = 11.06 m.
- Azimuth edges +-0.8796 rad (+-50.4 deg). Elevation edges +-0.5969 rad (+-34.2 deg).

**Depth rule** (per ray, i = row, j = column):

```
k* = the smallest range index k in 1..63 with logit[i, j, k] > 0     (bin 0 is never used)
depth[i, j] = (k* + 0.5) * b        (radial distance in metres, along the ray)
depth[i, j] = NaN                   if no k in 1..63 has logit > 0
```

So depth takes only the discrete values 0.2593, 0.4321, 0.6050, ... m (bin centres from k = 1).
This quantization (17.3 cm) is the main limit on map sharpness.

## 7. Stage 4: depth map to 3D points

Ray angles at the **centres** of the grid cells:

```
d_az = (0.8796 - (-0.8796)) / 128 = 0.0137438 rad      az_j = -0.8796 + (j + 0.5) * d_az   (j = 0..127)
d_el = (0.5969 - (-0.5969)) / 64  = 0.0186531 rad      el_i = -0.5969 + (i + 0.5) * d_el   (i = 0..63)
```

In the camera convention, azimuth is positive to the right (column 0 is the left edge), and
elevation is positive downwards (row 0 is the top). The camera-frame direction is
(tan az, tan el, 1) normalized. In `radar_link` (x fwd, y left, z up) the unit ray is:

```
n = sqrt(1 + tan(az_j)^2 + tan(el_i)^2)
u[i, j] = ( 1/n,  -tan(az_j)/n,  -tan(el_i)/n )
```

and the point is `p[i, j] = depth[i, j] * u[i, j]` (NaN rays give NaN points). The camera-to-radar
offset of the training rig (~4 cm) is ignored: the ray origin is the radar.

All 64 rays of column j share one horizontal direction: atan2(u_y, u_x) = -az_j. The planar scan
(Stage 6) uses this.

## 8. Stage 5: obstacle filter

Each point p (in `radar_link`) is moved into `base_footprint`: q = R p + t, with R = identity and
t = (0.100, 0.070, 0.190). Each point then gets one label. **Later rules override earlier ones**:

| Order | Label | Condition (q in base_footprint) |
| --- | --- | --- |
| start | kept | default |
| 1 | overhead | q_z > 1.0 m (max_height) |
| 2 | floor | q_z < 0.15 m (min_height) |
| 3 | far | horizontal distance from the radar, hypot(q_x - 0.100, q_y - 0.070) > 8.0 m (max_range) |
| 4 | robot | inside the robot outline grown by 0.05 m: -0.25 <= q_x <= 0.16 and -0.21 <= q_y <= 0.21 |
| 5 | no return | p is NaN |
| 6 | near | label is still "kept" and the 3D distance from the radar \|p\| < 0.45 m (min_depth) |

Kept points are the obstacles. Why each rule exists:
- **Floor:** the model draws the floor about 0.21 m too low near the centre, and up to 0.14 m high
  at the edges of its view, so the cut is at 0.15 m, not 0.
- **Near zone:** while the robot moves, the model returns hundreds of false points at its two
  shortest depths (0.26 and 0.43 m). At rest it returns none.

**Range calibration.** The model reads obstacles about 0.15 m short (tape measurements, 0.7-1.6 m).
Kept points are pushed out along their own ray *after* the labels are decided:

```
p' = p * (|p| + 0.15) / |p|
```

All filter decisions use the uncalibrated p. Only the published obstacle positions, and the scan
ranges, use p'.

## 9. Stage 6: planar laser scan

One beam per azimuth column; 128 beams. Beams run counter-clockwise (right to left), so
**beam k = column 127 - k**:

```
angle_increment = d_az = 0.0137438 rad (0.787 deg)
angle_min = -(az_min + (128 - 0.5) * d_az) = -0.8727 rad (-50.0 deg)     angle_k = angle_min + k * d_az
```

For each column, considering its 64 points:

```
if any point in the column is "kept":
    range = min over kept points of hypot(p'_x, p'_y)       (horizontal distance, calibrated)
elif any point is floor, overhead or far:
    range = +inf          (column observed, no obstacle in the 0.15-1.0 m band)
else:
    range = NaN           (nothing usable: no return, only near-zone or robot points)
```

Scan metadata:
- frame `radar_link`, stamp = the radar frame's capture time;
- range_min = 0.05 m;
- range_max = 8.0 + 0.15 = 8.15 m;
- time_increment = 0 (all beams are simultaneous);
- scan_time = the time since the previous scan.

Note the horizontal range: a point at radial distance d and elevation el contributes
(d + 0.15) cos(el). Columns therefore take many distinct values even though d is quantized.

## 10. Stage 7: odometry (wheels + IMU)

Source: the TurtleBot3 Waffle Pi base. Its OpenCR board reports at 20 Hz:
- **wheel joint angles** (radians, left and right);
- **IMU orientation** (the board's own fused quaternion).

The robot's driver ran with `odometry.use_imu: true`. Heading comes from the IMU, and travel from
the wheels:

```
r = 0.033 m (wheel radius)                     (wheel separation 0.287 m: used only without the IMU)

for each new joint sample n (with the IMU yaw psi_n interpolated to its time, unwrapped,
                              relative to the first sample):
    ds_n     = r * ((L_n - L_{n-1}) + (R_n - R_{n-1})) / 2          # metres travelled
    theta_mid = (psi_n + psi_{n-1}) / 2                             # heading at mid-step
    x_n = x_{n-1} + ds_n * cos(theta_mid)
    y_n = y_{n-1} + ds_n * sin(theta_mid)
    theta_n = psi_n
```

with (x_0, y_0, theta_0) = (0, 0, 0). This is the pose of `base_footprint` in `odom`.

On the 2026-11-21 13:27 recording (25.2 m), this formula reproduces the driver's live odometry to
0.0 cm and 0.00 deg. Without the IMU (theta from the wheel difference, (dR - dL) r / 0.287), skidding
wheels corrupt the heading. On one run a dragged cable caused 155 deg of false rotation. The IMU is
what makes the maps consistent.

## 11. Stage 8: occupancy mapping

### 11.1 Inputs

- The scans of Stage 6, each with its capture time t_c (and, for the animation, its arrival time t_a).
- The odometry poses of Stage 7, with their times.

### 11.2 Pose of each scan

Base pose at t_c, by **linear interpolation** of the odometry samples bracketing t_c (x, y, and
the unwrapped heading). The radar pose in `odom` is the base pose composed with the mount (2D):

```
X_r = x + 0.100 cos(theta) - 0.070 sin(theta)
Y_r = y + 0.100 sin(theta) + 0.070 cos(theta)
Theta_r = theta + 0
```

The 0.19 m height is irrelevant in 2D.

### 11.3 Reference mapping algorithm

This is the algorithm of the map animation. Its final map matches the slam_toolbox odometry-only map
(section 11.4) to 95 % of occupied cells within one cell.

Grid: cell size **c = 0.05 m**. A world point (X, Y) belongs to cell (floor(X / c), floor(Y / c)).
Two integer counters per cell: `pass` and `hit`, both 0 at the start. Scans are processed one at a
time, in order of arrival.

For each scan, for each beam k with range rho_k:

```
if rho_k is NaN or +inf or <= 0:          skip the beam (no free space is claimed either)
alpha = Theta_r + angle_k                  # beam direction in odom
L = min(rho_k, 8.1)                        # 8.1 m: slam_toolbox's max_laser_range
sample points s = 0, c/2, 2(c/2), ... <= L along the beam:
    P(s) = (X_r + s cos(alpha), Y_r + s sin(alpha))
the cells containing these samples, each counted ONCE per beam:   pass[cell] += 1
if rho_k <= 8.1:                           # a real end point (not clipped)
    E = (X_r + rho_k cos(alpha), Y_r + rho_k sin(alpha))
    hit[cell(E)] += 1
```

Cell state, after any number of scans:

```
if pass > 2:                               # min_pass_through = 2: needs at least 3 passes
    occupied   if hit / pass > 0.1          # occupancy_threshold = 0.1
    free       otherwise
else:
    unknown
```

Samples stop at the largest multiple of c/2 that is <= L. So the end cell gets a `pass` from the same
beam only if one of those samples falls inside it. It usually does, but not always: the end point can
lie up to 2.5 cm beyond the last sample, across a cell boundary. Implement it exactly this way: the
`hit` always goes to the end point's cell. A cell that beams keep ending in gets hit/pass close to 1,
and a cell crossed by many beams and rarely hit becomes free.

### 11.4 Equivalent library configuration

The maps in `maps.png` were made with slam_toolbox 2.6.10 (ROS 2 Humble, `async_slam_toolbox_node`,
Karto mapper) in mapping mode, with the same scans and odometry TF. Its parameters were its own
defaults, except:

| Parameter | Value | Why |
| --- | --- | --- |
| use_scan_matching | false | poses from odometry only |
| do_loop_closing | false | no loop closure |
| minimum_travel_distance / minimum_travel_heading | 0.0 / 0.0 | insert every scan |
| minimum_time_interval | 0.2 s | scans arrive at ~4-5 Hz (slam_toolbox drops any scan closer than this to the previous one) |
| resolution | 0.05 m | |
| min_laser_range / max_laser_range | 0.06 / 8.1 m | just inside the scan's 0.05-8.15 m |
| occupancy_threshold / min_pass_through | 0.1 / 2 | (defaults, listed for clarity) |
| odom_frame / base_frame / map_frame | odom / base_footprint / map | |

With matching off, slam_toolbox's map -> odom transform stays identity, so the map frame is the odom
frame. Differences from 11.3: slam_toolbox skips scans less than 0.2 s apart, and its ray tracing
differs slightly. Both are within the 5 % disagreement.

## 12. Timing and synchronization

- **One clock.** All stamps (radar capture, odometry, IMU) are the same Jetson system clock.
- **Scan pose time = capture time** t_c (the first UDP packet of the radar frame). This is why the
  scan stamp is the capture time and not the publish time: at 0.15-0.20 m/s, a 0.3 s offset would
  misplace the scan by 5-6 cm.
- **Arrival time** t_a is about t_c + 0.3 s. A "live" animation shows a scan from t_a onwards, while
  it is placed at the pose for t_c.
- **Rates:** radar 20.06 frames/s; depth maps and scans about 4-5 Hz, irregular (newest-frame
  policy); odometry, wheel joints and IMU 20 Hz.
- **Recording.** Each drive is a ROS 2 bag with `/radar/depth/scan`, `/radar/depth/points`,
  `/odom`, `/tf`, `/tf_static`, `/base/native_imu`, `/base/native_joint_states` and others. Every raw
  radar frame the network used is also saved as int16 `.npy`, with its timestamp, so the depth can be
  recomputed.

## 13. End-to-end pseudocode

```python
B = 0.1728508; C = 0.05; MOUNT = (0.100, 0.070); FOOT = (-0.20, 0.11, -0.16, 0.16)
AZ = -0.8796 + (arange(128) + 0.5) * (1.7592 / 128)          # column azimuths (right +)
EL = -0.5969 + (arange(64) + 0.5) * (1.1938 / 64)            # row elevations (down +)
U = rays(AZ, EL)                                             # (64,128,3) unit rays in radar_link, section 7

def depth_map(raw_int16_frame):                              # stages 2-3
    iq = iiqq_to_complex(raw_int16_frame)                    # (64,3,4,256)
    rd = fftshift(fft(fft(iq, axis=3), axis=0), axes=0)
    mimo = zeros((64,2,8,256), complex64)
    mimo[:,0,2:6] = rd[:,1]; mimo[:,1,0:4] = rd[:,0]; mimo[:,1,4:8] = rd[:,2]
    S = fftshift(fft2(mimo, axes=(1,2)), axes=(1,2))
    x = stack([sqrt(abs(S) * 1e-6), angle(S) % (2*pi)], -1)[None].astype(float32)
    logits = onnx_model(x)[0]                                # (64,128,64)
    occ = logits[..., 1:] > 0
    d = (argmax(occ, -1) + 1 + 0.5) * B
    d[~occ.any(-1)] = nan
    return d

def scan(depth):                                             # stages 4-6
    p = depth[..., None] * U                                 # radar_link points
    q = p + (0.100, 0.070, 0.190)                            # base_footprint
    label = 'kept'; label[q.z > 1.0] = 'overhead'; label[q.z < 0.15] = 'floor'
    label[hypot(q.x-0.100, q.y-0.070) > 8.0] = 'far'
    label[inside(q.xy, FOOT grown by 0.05)] = 'robot'; label[isnan(p)] = 'none'
    label[(label == 'kept') & (norm(p) < 0.45)] = 'near'
    h = hypot(*(p * (norm(p) + 0.15) / norm(p))[..., :2].T)  # calibrated horizontal range
    ranges = per column: min h over kept | +inf if any floor/overhead/far | NaN
    return ranges[::-1]                                      # beam k = column 127-k

def odometry(joints, imu):                                   # stage 7, section 10
    ...

pass_, hit = Counter(), Counter()
for s in scans_in_arrival_order:                             # stage 8
    x, y, th = interp(odometry, s.t_capture)
    Xr, Yr = x + 0.1*cos(th) - 0.07*sin(th), y + 0.1*sin(th) + 0.07*cos(th)
    for k, rho in enumerate(s.ranges):
        if not finite(rho) or rho <= 0: continue
        a = th + (-0.8727 + k * 0.0137438); L = min(rho, 8.1)
        cells = {cell(Xr + t*cos(a), Yr + t*sin(a)) for t in arange(0, L + 1e-9, C/2)}
        for c in cells: pass_[c] += 1
        if rho <= 8.1: hit[cell(Xr + rho*cos(a), Yr + rho*sin(a))] += 1
state(c) = unknown if pass_[c] <= 2 else (occupied if hit[c]/pass_[c] > 0.1 else free)
```

## 14. All parameters in one table

| Group | Parameter | Value |
| --- | --- | --- |
| Radar | profile | 77 GHz start, 67.75 MHz/us, 256 samples at 5 Msps, 3 TX TDM x 4 RX, 64 loops, 49.85 ms frames |
| Radar | range resolution / max range | 0.04321 m / 11.06 m |
| Model grid | elevation x azimuth x range | 64 x 128 x 64 |
| Model grid | azimuth / elevation span | +-0.8796 rad / +-0.5969 rad, cell-centred |
| Model grid | range bin b | 0.1728508 m; depth = (k + 0.5) b, k >= 1 |
| Model | occupied if | logit > 0 |
| Mount | radar in base_footprint | (0.100, 0.070, 0.190) m, level, yaw 0 |
| Filter | min_height / max_height | 0.15 / 1.0 m above the floor |
| Filter | max_range (horizontal, from the radar) | 8.0 m |
| Filter | min_depth (near zone, 3D from the radar) | 0.45 m |
| Filter | robot outline + margin | x -0.20..0.11, y -0.16..0.16, + 0.05 m |
| Filter | range calibration | +0.15 m along the ray, after labelling |
| Scan | beams / angle_min / increment | 128 / -0.8727 rad / 0.0137438 rad |
| Scan | range_min / range_max | 0.05 / 8.15 m |
| Odometry | wheel radius / separation | 0.033 / 0.287 m; heading from the IMU |
| Mapping | cell size | 0.05 m |
| Mapping | ray sampling step | 0.025 m (half a cell), each cell once per beam |
| Mapping | max traced range | 8.1 m (longer ranges: free up to 8.1 m, no hit) |
| Mapping | known if / occupied if | pass > 2 / hit / pass > 0.1 |
| Mapping | +inf / NaN beams | skipped |
| Driving (for the recorded maps) | speed caps | up to 0.15-0.20 m/s, 0.35 rad/s |

## 15. Reference numbers to check a re-implementation

Recording `recordings/2026-11-21_132752_loop` (driven at up to 0.20 m/s, through a room and a
corridor; ended on its start mark):

| Quantity | Value |
| --- | --- |
| Recording length | 190 s |
| Depth scans (`/radar/depth/scan`) | 823 |
| Odometry / joints / IMU rate | 20.0 Hz each |
| Distance driven (odometry) | 25.2 m |
| Odometry end point vs start | 0.545 m (x -0.544, y +0.021), heading -2.1 deg |
| Occupied cells, reference algorithm (11.3) | 4286 |
| Occupied cells, slam_toolbox odometry-only (11.4) | 4369 |
| Agreement | 95.2 % of slam_toolbox's occupied cells lie within one cell of the reference map, and 95.7 % the other way round |

Recording `recordings/2026-11-21_124819_loop` (0.15 m/s, a ~3.4 x 1.75 m rectangle, ended on the
start mark): 518 scans, 10.2 m driven, odometry ends 0.19 m from the start.

Depth values seen in practice are bin centres only: 0.2593, 0.4321, 0.6050, 0.7778, 0.9507, ... m.

## 16. Simulating the sensor without the radar or the network

To test the mapping stages in a simulator, replace stages 1-3 with a depth renderer that has the same
grid and the same errors.

**Geometry.** Cast the 64 x 128 rays of section 7 from the radar pose into the scene. depth = the
first intersection's radial distance, or NaN beyond 11.06 m.

**Quantization.** Replace the distance by the centre of its range bin: (floor(d / b) + 0.5) b, with
bin 0 (< 0.173 m) treated as no return.

**Measured errors of the real model** (lab, 2026-11-15 to -21):
- Obstacles read about 0.15 m short at 0.7-1.6 m (single readings scatter about +-0.09 m).
  Stage 5's +0.15 m corrects this.
- Frame-to-frame jitter: while the robot moves 1 cm between scans, beam ranges change by a median
  5.4 cm (10th percentile 0.9 cm, 90th percentile 35 cm). At rest the straight-ahead range scatters
  about +-4 cm.
- The floor appears about 0.21 m below its true height in the middle of the view, and up to 0.14 m
  above it at the edges.
- While moving, hundreds to over a thousand false returns per frame at the two shortest depths
  (0.26 and 0.43 m), and none at rest. Near wide obstacles, the near floor is also drawn at 0.26 m
  at rest.
- Rate 4-5 Hz, irregular; capture-to-output latency about 0.3 s.

**Odometry.** Integrate true wheel travel with a few percent scale noise. Take the heading from a
gyro with small drift: the real loops close to 0.2-0.5 m over 10-25 m. Wheel-only heading needs
occasional skid errors of tens of degrees.

## 17. Rendering conventions (figures and animation)

These are needed only to reproduce the look of `maps.png` and the animation.
- **Colours:** occupied #0b0b0b; free #fcfcfb; unknown #e1e0d9; odometry path #eb6834 (dashed,
  2 px); SLAM path #2a78d6; robot and radar view #2a78d6 (view fan at 16 % opacity); start #0b0b0b
  dot.
- **Map orientation:** x (the start heading) to the right, y (left) up; equal axis scales; 5 cm
  cells drawn as nearest-neighbour pixels.
- **Animation:**
  - 30 fps at real speed, H.264, 1280 px wide.
  - A scan enters the map at its arrival time, and the robot pose is interpolated from odometry at
    the frame time.
  - The view fan shows the latest scan, with beams without an obstacle drawn 2.5 m long.
  - Video t = 0 is the first message of the recording.

## 18. Known limitations

- **Range steps.** The 17.3 cm range bins make walls 20-30 cm thick in the map (about +-10-15 cm
  precision).
- **No pose correction.** Map consistency depends entirely on odometry. Drift was 0.2-0.5 m over
  10-25 m with the IMU, and up to 3.5 m without it when the wheels skidded.
- **Near blind zone.** The 0.45 m near zone is required while moving, so nothing closer than that
  is mapped.
- **2D slice only.** Field of view 100 deg (azimuth) x 68 deg (elevation); 4-5 Hz.
- **Tested environment.** The model and its error figures are from one indoor lab (room and
  corridor). Adverse conditions (smoke, darkness, dust) have not been tested yet.
