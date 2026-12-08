# radar_depth_navigation: navigation from the trained model's depth maps

This package runs the trained mmWave depth model live in ROS 2, as the node `radar_depth`.
The radar streams raw I/Q through the DCA1000 with the chirp profile the model was trained
on (profile "A"), and each frame becomes a 64 × 128 depth map, published as an image and as
a point cloud in `radar_link`. It replaces the radar's on-chip point cloud
(`awr1843_driver`); the camera was only used to train the model.

```text
AWR1843BOOST ──60-pin ribbon──► DCA1000EVM ──Ethernet (UDP)──► radar_depth ──► radar/depth/*
     └────────── USB, XDS110 command port (profile A) ───────────────►┘     (model on the GPU)
```

Steps 1 and 2 of the learned navigation path are here ([PROGRESS.md](PROGRESS.md)):
`radar_depth` publishes everything the model sees, floor included, and `depth_obstacles`
keeps only obstacles and feeds them to `radar_navigation`'s ageing occupancy grid. Both
launches are for a stationary robot: they start no base, motor or control nodes.
The first motion goal, a slow straight approach that stops before an obstacle, is
`approach.launch.py` ([below](#approach-and-stop-goal-1)); its floor runs are supervised only.

It is kept apart from the radar-only stack in `radar_navigation`, but builds on it: it uses
that package's measured radar mount (`config/radar_mount.yaml`) and radar-port helpers.

## Where things are

```text
~/mmwave_depth/
├── radar_depth_navigation/                   this package
├── radar0_default_18h_32835901_step264329/   model bundle (the default); new versions go next to it
├── recordings/                               ROS bags recorded with the robot (empty floor, ...)
└── build/  install/  log/                    colcon output
```

`~/mmwave_depth` is its own ROS workspace on top of `~/radar_integration_ws`. Build it after
any change to that workspace, or after adding files here:

```bash
source /opt/ros/humble/setup.bash
source ~/radar_integration_ws/install/setup.bash
cd ~/mmwave_depth && colcon build --symlink-install
```

## Run

In a new terminal, one line sets up both workspaces:

```bash
source ~/mmwave_depth/install/setup.bash
ros2 launch radar_depth_navigation depth.launch.py               # headless
ros2 launch radar_depth_navigation depth.launch.py viewer:=true  # + browser view on port 8765
```

`viewer:=true` starts `depth_viewer`, a browser page on port 8765. Over VS Code Remote-SSH the
port is forwarded to your laptop; open `http://localhost:8765`. It is the model bundle's
viewer (depth image, top-down view, hover readouts, table view) with two additions. With
`obstacles.launch.py` running, the top-down points are coloured by what the floor filter did
with each ray: obstacle kept, floor removed, or ignored. A third panel shows the occupancy grid
that radar_node builds, on the same scale and around the radar. The viewer only subscribes to
topics, so it also shows a replayed recording.

**Ctrl+C** halts the DCA1000 and reboots the radar through it, which leaves the radar idle
(xwr's documented stop). The node owns the radar's command port and the DCA1000 link, so do
not run it alongside `radar_navigation`'s `system.launch.py` or `dca.launch.py`,
`radar_viewer` or the bundle's `live_depth.py`. If one of those holds the radar's port,
`radar_depth` refuses to start before it sends anything to the hardware.

Launch arguments:

| Argument | Default | Meaning |
| --- | --- | --- |
| `bundle` | `~/mmwave_depth/radar0_default_18h_32835901_step264329` | Exported model bundle |
| `python` | `~/mmwave_ros_env/bin/python3` | Python environment for the node ([below](#python-environment)) |
| `prefer` | `auto` | onnxruntime: `auto` = CUDA, else CPU. `tensorrt` crashes with this export on TensorRT 10.3 |
| `cli_port` | empty | Radar command port; empty = the XDS110's interface 00 |
| `radar_tf` | `true` | Publish the measured `base_footprint` → `radar_link` mount |
| `viewer`, `viewer_port` | `false`, `8765` | Browser viewer (depth; with step 2 also the filter and the occupancy grid) on localhost |

`ros2 run radar_depth_navigation radar_depth --ros-args -p bundle:=<dir>` runs the node alone.

## Obstacles and occupancy (step 2)

```bash
ros2 launch radar_depth_navigation obstacles.launch.py              # takes depth.launch.py's arguments too
```

```text
radar/depth/points ─► depth_obstacles ─► radar/depth/obstacles ─► radar_node (radar_navigation, as /radar_front)
                                                                    ├─► /radar_front/points     (reactive controller input)
                                                                    └─► /radar_front/occupancy  (Nav2 local costmap input)
```

`depth_obstacles` moves every point into `base_footprint` (z = 0 on the floor the wheels
stand on) with the measured radar mount. It then drops:
- **floor:** below `min_height` (0.15 m), which includes points the model puts under the floor;
- **overhead:** above `max_height` (1.0 m), things the robot passes under;
- **far:** more than `max_range` (8.0 m) from the radar, horizontally;
- **robot:** inside the robot's outline plus 5 cm. The model has never returned a point
  there; this is a safety net;
- **near:** would-be obstacles within `min_depth` (0.45 m) of the radar. While the robot moves,
  the model returns hundreds of false obstacles there, at its two shortest depth steps (0.26 and
  0.43 m), and none at rest (PROGRESS.md, 2026-11-16). `approach.launch.py`'s `min_depth` is the
  same argument, so the occupancy grid and the approach controller ignore the same zone.

It keeps one point per 5 cm cube (`voxel`), which leaves radar_node's 10 cm grid unchanged and
cuts its Python work. radar_node is `radar_navigation`'s own, unmodified, under the topic names
its controller and Nav2 already read. Since the depth maps arrive about 0.3 s after capture,
the launch raises radar_node's `max_frame_age` from 0.3 to 0.6 s. radar_node also requires an
obstacle in 2 frames within 0.5 s before marking it (`confirmations`), which drops the model's
single-frame false returns while moving. Also adjustable: `fixed_frame` (default
`base_footprint`, valid while stationary).

**What the grid gives up for this.** It does not show anything within 0.45 m of the radar, even
at rest. It ignores obstacles lower than 0.15 m, and new obstacles appear one frame later
(about 0.2 s). On the moving parts of the 2026-11-16 approach runs, these settings cut moving
grids with false cells in the empty 0.6 m ahead from 61% to 0% (run 3) and from 38% (up to 6
cells) to 25% (at most 1 cell, run 4). The reflector stayed in every grid. The cause, the
model's response to the radar's own motion, is still there; `radar_depth`'s ego-motion Doppler
compensation (`ego_doppler:=true`, not yet tried live) aims at it, and would let these limits relax.

**The model draws the floor 0.21 m too low.** On the lab floor it shows the floor as a flat,
steady plane about 0.40 m below the radar. The radar's antenna centre was tape-measured at
0.19 m above the floor (2026-11-15), so the mount is right and the offset is the model's own,
probably learned from its training rig's height. The floor points therefore land about 0.2 m
under the floor, and the 0.15 m cut removes them with room to spare. Whether the model also
misplaces real obstacles is what the box test (step 3) will show.

The 60 s empty-floor recording is kept in `~/mmwave_depth/recordings/2026-11-15_empty_floor`.
To try other filter settings on it without the radar:

```bash
export ROS_DOMAIN_ID=88    # keep the replay away from the robot's topics
ros2 run radar_depth_navigation depth_obstacles --ros-args -p use_sim_time:=true -p min_height:=0.15 &
ros2 run radar_navigation radar_node --ros-args -r __ns:=/radar_front -p use_sim_time:=true \
    -p input_topic:=/radar/depth/obstacles -p max_frame_age:=0.6 -p confirmations:=2 &
ros2 bag play --clock 100 ~/mmwave_depth/recordings/2026-11-15_empty_floor --topics /radar/depth/points /tf_static
```

Then stop the two nodes with `kill %1 %2`. `/radar_front/occupancy` should have no occupied
cell on the open floor ahead.

## Approach and stop (goal 1)

The robot drives straight ahead at 0.05 m/s and stops for good 0.60 m before the nearest
obstacle in front of it. Nothing more: no turning, no avoidance, no restart.

```text
radar/depth/obstacles ─► depth_approach ─► /radar/cmd_vel_safe ─► base_watchdog ─► OpenCR
                              ▲                                      ▲   (radar_navigation,
     /radar/enable (approach_go, held by the operator) ──────────────┴──  unmodified, dry by default)
```

`depth_approach` takes each obstacle cloud from `depth_obstacles` (floor, overhead and robot
already removed), moves it into `odom` with the robot's pose at the radar frame's capture time,
and on every 20 Hz tick moves it back to the robot's pose now. The model's 0.3 s latency is thus
made up for with odometry. The **gap** is the distance from the robot's front (x = 0.11 m in
`base_footprint`: the radar's antenna centre, 0.10 m ahead of the wheel axle, plus 1 cm) to the nearest
obstacle point in the corridor |y| ≤ 0.26 m ahead (robot half-width 0.16 m + 0.10 m), in each
of the last 3 depth frames. The controller acts on the gap **2 of those 3 frames agree on**: while
the robot moves, the model now and then fills one frame with hundreds of false returns at its
shortest depth (0.26 m), and on 2026-11-16 single frames like that stopped the first two floor runs
after 2 and 5 cm. A real obstacle shows in frame after frame; the rule costs one frame (0.22 s,
about 1 cm at 0.05 m/s) and still tolerates one frame that misses it. Approach runs also raise the
floor cut to 0.15 m (`min_height`), above the floor the model draws at the edges of its view.

**Blind within 0.45 m of the radar while moving.** In motion the model fills its two shortest depth
steps (0.26 and 0.43 m) with hundreds to over a thousand false returns in *every* frame; at rest it
puts nothing there. The third floor run stopped after 0.21 m on two such frames. So `depth_approach`
ignores returns within `min_depth` (0.45 m) of the radar. Beyond that, the model tracked the
reflector correctly while moving. `stop_gap` is 0.60 m so the robot stops when the obstacle reaches
depth step 3 (0.61 m), a full step before it would fall into the ignored zone. The price: anything
that *appears* within about 0.35 m of the robot's front (from the side, say) is not seen. Supervised
runs only. Replaying the three recorded runs through these rules: no false stop.

**Motion notch (`motion_notch_m`, default 1.04 m in `approach.launch.py`).** Most of the radar
energy within the first metre is fixed to the radar itself (antenna leakage, the robot's own
structure) and stays at zero Doppler while driving; a few percent, mostly floor, smears off zero
Doppler, and the model draws that as false objects. While odometry reports motion (> 0.01 m/s),
`radar_depth` attenuates every non-zero-Doppler bin closer than 1.04 m by x0.1 before the model
(`ego_doppler.near_doppler_notch`: range and Doppler FFTs, scale, inverse FFTs, so the bundle's own
preprocessing still runs). Never at rest: applied to a still robot it creates false returns. Tuned
offline on the raw frames of floor runs 5 and 6 (2026-11-16) and the occupancy grid rebuilt with
radar_node's own code: the grid's distance to the obstacle while driving is off by a median of
0.00 m (corner reflector) and -0.20 m (wide obstacle), against -0.40 / -0.50 m without the notch
(figures in `recordings/2026-11-16_approach_run6_notch/`). The price: anything that really moves
within 1.04 m of the radar is attenuated too while the robot drives. A global ego-motion phase
correction (`ego_doppler:=true`) was tried first and made things worse; it stays off.

A run stops, and stays stopped, at the first of:

| Reason | When |
| --- | --- |
| `obstacle` | gap − speed × 0.25 s ≤ `stop_gap` (0.25 s: the measured time for a stop to take effect) |
| `max_travel` | odometry says the robot covered `max_travel` (1.0 m) since the start: the backstop if the model misses the obstacle |
| `stale_perception` | no obstacle cloud captured in the last 0.8 s (normally 0.3–0.52 s) |
| `stale_odometry` | no odometry in the last 0.3 s |
| `enable_released` | the operator let go: key, Ctrl+C, or `approach_go` exited |

A run starts only on a fresh press of the enable lease (absent for ≥ 1 s before), with fresh
perception and odometry, and with the corridor clear beyond `start_gap` (0.80 m). Otherwise the
press is refused. Holding the enable after a stop never restarts the robot. Underneath,
`base_watchdog` keeps its own guards: dry unless launched with `actuate:=true`, 0.05 m/s cap,
the same enable lease, fresh commands, odometry and motor telemetry, and stopping if a second
command source appears. The robot's power switch remains the emergency stop.

**Accuracy to expect.** The model reports depth in 0.173 m bins. In the closed-loop simulation
(`tests/test_approach.py`, measured latencies and stop delay), the robot comes to rest within half a
bin (±0.09 m) of `stop_gap`, with about 1 cm of travel after the stop decision. That is if the model
places the obstacle correctly, which the box check below has to show first.

### Procedure

Every terminal: `source ~/mmwave_depth/install/setup.bash` and the same `ROS_DOMAIN_ID` (30 here,
from `~/.bashrc`).

**1. Box check, stationary (no base; motors may be off).** Does the model see the obstacle, at
the right distance, inside the corridor?

```bash
ros2 launch radar_depth_navigation approach.launch.py base:=false viewer:=true
```

Every 2 s `depth_approach` logs the gap, the nearest corridor point and its count. Put the test
object straight ahead at tape-measured gaps (robot front to object): 1.5, 1.0, 0.7 and 0.5 m, and
compare. Use something at least 0.4 m tall: the model draws the floor 0.21 m too low, and if it
draws objects low too, short ones fall under the 0.15 m floor cut. In the viewer, check that an
object on the robot's left shows on the left. Go on only if the object is in the corridor at
each distance, within about 0.2 m.

**2. Dry run with the base (battery on, wheels on the floor; the motors hold still).**

```bash
ros2 launch radar_depth_navigation approach.launch.py viewer:=true        # actuate defaults to false
ros2 run radar_depth_navigation approach_go                               # second terminal
```

`approach_go` shows the settings and `base: dry run`, waits for Enter, then holds the enable and
shows the gap, the travel and the watchdog's state (`dry`). The wheels do not turn, so the gap never
closes. Press any key to end the run.

**3. Supervised floor run.** Clear area, someone at the power switch. Put the object straight ahead
at a gap **greater than `max_travel` + 0.2 m** (1.3 m with the defaults). Then, if the model misses
it, the backstop stops the robot about 0.3 m short.

```bash
ros2 launch radar_depth_navigation approach.launch.py actuate:=true viewer:=true
ros2 run radar_depth_navigation approach_go                               # Enter starts, any key stops
```

The run takes about 16 s. After the stop, `approach_go` waits for the robot to come to rest and
prints the gap the model measures then, the travel and the overshoot. Tape-measure the real gap
right away and note it with the run number. Each run is appended to
`~/mmwave_depth/recordings/approach_runs.jsonl` (start gap, stop reason, gap and travel at the stop,
gap at rest, overshoot, settings). Record each session:

```bash
ros2 bag record -o ~/mmwave_depth/recordings/<date>_approach /radar/depth/image /radar/depth/points \
    /radar/depth/obstacles /radar/depth/approach_status /radar/cmd_vel_safe /radar/enable /odom /tf \
    /tf_static /base/watchdog_status /base/driver_cmd_vel /radar_front/occupancy
```

### Calibrated distances

The model reads obstacles **0.14-0.17 m short** (tape, 2026-11-16: run 5 1.13/0.96 m and 0.70/0.54 m,
run 7 ~1.6/~1.43 m and 0.90/0.76 m, radar board front to the obstacle). `depth_obstacles` therefore
publishes every obstacle point `range_offset` (0.15 m) further out along its ray, after its filter
decisions, which keep the model's own distances. Gaps in `depth_approach`, the occupancy grid and
the run log are thus true distances. The ignored near zone (`min_depth` 0.45 m) is in the model's
distances, and the stop must come while the obstacle is still a depth step (0.17 m) outside it, so
`stop_gap` cannot be below 0.60 m + `range_offset`: `stop_gap:=auto` (default) is 0.75 m, the same
physical stop as before, now stated truly. Shrinking the near zone to stop closer was tried on the
recorded runs and rejected: near a wide obstacle it lets false returns through (run 6, 15 confirmed
false readings at 0.35 m) and, even at rest, the model draws the near floor at 0.18-0.30 m there.

### Going around the obstacle (`avoid:=true`)

```bash
ros2 launch radar_depth_navigation approach.launch.py actuate:=true avoid:=true viewer:=true
ros2 run radar_depth_navigation approach_go                               # one press runs it all
```

**Never start a run with anything within about 0.6 m of the robot's front:** that is inside the
ignored near zone (`min_depth`), so the radar cannot see it at all.

After the obstacle stop the robot, still under the one enable press:
1. **settles** 1.5 s, so the plan uses frames captured at rest (which the model gets right);
2. **plans**: for turns of 15-60 deg each way it rotates the obstacle points into that heading and
   takes the smallest turn whose corridor, widened to +-0.36 m for passing beside the obstacle, is
   clear for `avoid_clear` (1.0 m); ties go away from the obstacle. It refuses (`too_close_to_turn`)
   if a point is within 0.40 m of the turning centre (the robot sweeps 0.26 m), and stops with
   `no_free_side` if nothing is clear. `avoid_side:=left` or `right` considers only that side,
   with turns up to 90 deg (beyond the radar's view, so step 4 decides);
3. **turns in place** at `turn_rate` (0.2 rad/s) by odometry, easing off a reaction time early
   (`turn_timeout` if the turn takes 4 s longer than it should);
4. **settles** again and **checks** with the new view that the corridor ahead is clear for
   `avoid_clear` (the radar sees only +-50 deg, so the plan treats unseen space as free: this check
   is the real gate; `blocked_after_turn` otherwise);
5. **escapes** `avoid_distance` (0.6 m) in **verified hops** of 0.3 m (`escape_hop`): each hop
   starts only after the view at rest shows the corridor clear for the hop plus `stop_gap`, then
   stops (`avoided`), or `obstacle` if a recheck fails. During a hop the moving view is ignored:
   right beside a strong obstacle it fills the corridor with phantom returns at the nearest visible
   distance (floor run 8). Something that steps in during a hop is caught at the next recheck.

**Avoid from here:** with `avoid:=true`, a press while the obstacle is already within `start_gap`
skips the approach and starts at step 1 (settle and plan); the robot does not drive closer first.
Without `avoid`, such a press is refused as before.

Any lease release, stale input or failed check stops it for good.

**On the robot (2026-11-16, corner reflector with a paper roll to its right):**

| Run | Start | What happened |
| --- | --- | --- |
| 8 | 1.50 m (tape ~1.6) | stopped at 0.76 m; right turns blocked (0.58-0.69 m), left clear from +30 deg (1.58-1.77 m); turned 29.6 deg; new heading clear 1.76 m; the one-leg escape stopped after 0.035 m on the phantom band (this led to the hops) |
| 9 | 1.49 m | stopped at 0.76 m; right blocked, left only 0.88-0.94 m clear (< 1.0 m): `no_free_side`, no turn |
| 10 | 0.65 m (from here) | right blocked (0.61-0.88 m), left clear from +30 deg (1.42-1.59 m); turned 29.4 deg; 1.60 m clear; hop, recheck 1.60 m, hop: 0.60 m, `avoided` |

In the operator's photo the reflector sits slightly right of the robot's centre line and the paper
roll further right, so the left turn was the smaller clear one, and the radar's left/right agrees
with the scene (obstacle right of centre in both). The left-side readings of run 9 (0.88-0.94 m,
against 1.6-1.8 m in run 8 from about the same spot) are unexplained. `avoid_side` is tested in the
kinematic loop (forced right: -60 deg, 0.25 m clearance, `avoided`) but not yet on the robot.
Offline: `tests/test_avoid.py`; software-in-the-loop with the real nodes: `tests/sil_avoid.py`.

Launch arguments (besides those of `obstacles.launch.py` and `depth.launch.py`):

| Argument | Default | Meaning |
| --- | --- | --- |
| `base` | `true` | `false`: no base or odometry; `depth_approach` only reports the gap (step 1 above) |
| `actuate` | `false` | `base_watchdog` lets the motors turn. Supervised floor runs only |
| `speed` | `0.05` | m/s straight ahead. `base_watchdog` caps it at 0.05 by default |
| `stop_gap` | `auto` | m (true) from the robot's front to the obstacle at the stop; auto = 0.60 + `range_offset` (0.75) |
| `min_depth` | `0.45` | m from the radar; nearer returns are ignored (false while moving), by this controller and the occupancy grid |
| `start_gap` | `auto` | m; a run starts only if the corridor is clear beyond this; auto = `stop_gap` + 0.20 |
| `range_offset` | `0.15` | m added to the model's obstacle distances (calibration; 0 = the model's own) |
| `avoid` | `false` | after the obstacle stop: turn toward the free side and drive on |
| `avoid_distance`, `avoid_clear`, `turn_rate` | `0.6`, `1.0`, `0.2` | m driven after the turn (in 0.3 m verified hops); m the new heading must be clear; rad/s turning |
| `avoid_side` | `auto` | `auto`: the smaller clear turn; `left` / `right`: only that side, turns up to 90 deg |
| `max_travel` | `1.0` | m per run, by odometry |
| `half_width` | `0.26` | m; half-width of the corridor checked ahead |
| `min_height` | `0.15` | m; floor cut for `depth_obstacles` (the same in `obstacles.launch.py`) |
| `stop_source` | `depth` | `classical`: stop on the classical point cloud instead (below); `stop_gap` auto = 0.60, physical ranges |
| `classical` | `false` | `true`: run the classical point cloud and its grid as well (implied by `stop_source:=classical`) |

`radar/depth/approach_status` (`std_msgs/String` JSON, 5 Hz) has the state (`idle`, `driving`,
`stopped`, `refused`, `monitoring`), the reason, gap, nearest corridor point, perception and odometry
ages, and the current or last run. Do not run `radar_navigation`'s `drive.launch.py`,
`system.launch.py`, `radar_control` or teleop alongside: they own the same radar, base or topics.

### Stopping on the classical point cloud (`stop_source:=classical`)

`radar_depth` can also compute a classical radar point cloud from the same raw frames, in its own
thread (`classical.py`: Hann-windowed range and Doppler FFTs, CFAR like the radar's demo firmware,
angle FFTs): `classical:=true` on any of the three launch files. It runs at the radar's 20 Hz
(about 36 ms a frame) beside the model at 5 Hz, and adds
- `radar/classical/points` (x, y, z, doppler, snr): about 7 detections a frame, strong reflectors only;
- `/radar_classical/occupancy`: `radar_navigation`'s `radar_node` on it, set up as for the radar's
  own cloud (no floor cut, z -0.2 to 1.5 m, confirmations 1), next to `/radar_front/occupancy`;
- `radar/classical/obstacles`: `depth_obstacles` on it with floor cut -0.2 m, no range offset and a
  near zone of 0.20 m (`classical_min_height`, `classical_min_depth`), for the approach.

```bash
ros2 launch radar_depth_navigation approach.launch.py actuate:=true stop_source:=classical stop_gap:=0.78
tests/tuning/run_stop_compare.sh classical|depth STOP_GAP MAX_TRAVEL [DELAY_S]   # one recorded, scheduled run
```

A classical point is a reflector's strongest scattering point, which need not be its nearest face:
a corner reflector reflects from its inner corner, about 0.18 m behind the front edges a tape
measures to (2026-11-17). So 0.60 m to those edges is `stop_gap:=0.78`. The learned depth cannot
stop that close: `auto` (0.75 m) is its least.

Two guards (2026-11-17): `approach_go` will not start a run (at Enter or `--start-at`) with
`actuate:=true` unless `base_watchdog` reports the base hardware ready, and it says why (the
OpenCR's battery voltage and motor torque: with the robot's power off the OpenCR still answers over
USB but reads ~0 V). And a run ends with `base_not_moving` when odometry shows less than 0.01 m of
progress for 3 s while it commands motion (`stall_time`, `stall_travel`), so a run cannot sit
"driving" and lurch off when the power comes on later. A dry run (`actuate:=false`) now ends that
way after 3 s.

## Laser scan for SLAM (`scan:=true`)

```bash
ros2 launch radar_depth_navigation obstacles.launch.py scan:=true        # adds depth_scan
```

`depth_scan` turns each depth map into a `sensor_msgs/LaserScan` on `radar/depth/scan`, the input
2D SLAM libraries (slam_toolbox, Cartographer) expect. Every column of the depth map is one
azimuth, because its rays share one horizontal direction. So the scan has one beam per column: 128
beams from -50 to +50 degrees, 0.79 degrees apart, in `radar_link` with the depth map's capture
stamp. A beam's range is the horizontal distance from the radar to the column's nearest obstacle
under exactly `depth_obstacles`' filter and thresholds (the launch passes the same `min_height`,
`max_height`, `max_range`, `min_depth`, `range_offset`), so the scan and the occupancy grid see
the same obstacles. Beams follow REP 117: +inf where the column saw floor or overhead or far
returns but no obstacle, NaN where it saw nothing usable (no return, or only the near zone).
`range_max` is `max_range + range_offset` (8.15 m). The beam layout comes from the bundle's
`model.json`, so it also works on recordings without `radar/depth/info`.

A LaserScan is planar, so `radar_link` must be level (the measured mount is; the node warns above
2 degrees of tilt). The scan is optional: off by default, and its exit does not stop the radar.

**Scan viewer.** `scan_viewer:=true` starts `depth_scan` plus a light browser view of the scan at
http://localhost:8766 (`scan_viewer_port`; VS Code forwards it, PORTS tab). It draws the newest
scan top-down around the robot: each beam's nearest obstacle (dots joined where neighbouring beams
agree), the free space it saw, unknown beams dashed, the nearest obstacle labelled, range rings,
with a hover readout per beam (arrow keys too), a 2/4/8 m view, pause, and a table of all beams.
Tiles: nearest obstacle, beams with an obstacle, scan rate, and age at arrival (capture to viewer).
It only subscribes, so with a launch already running, start the two nodes in a second terminal
instead of restarting it:

```bash
ros2 run radar_depth_navigation depth_scan &
ros2 run radar_depth_navigation scan_viewer          # port:=... with --ros-args -p port:=8767
```

Replay check (2026-11-18, `tests/test_scan.py` for the synthetic cases): the 2026-11-17 stationary
record and avoid run 10 (driving and turning) through the node, 1879 scans paired with the recorded
`radar/depth/obstacles` by stamp. No recorded obstacle point is ever nearer than its beam; the
corridor gap from the scan equals the one from all kept points to 0.00 mm. The thinned obstacle
cloud reads up to 0.14 m farther in 15 of 528 run-10 frames: its 5 cm voxel can keep a point just
outside the corridor edge. In the lab every beam saw an obstacle within 8 m in every frame.

## SLAM baseline (slam_toolbox)

```bash
ros2 launch radar_depth_navigation slam.launch.py                      # live: needs scan:=true and the base's odometry
tests/tuning/slam_replay.sh ~/mmwave_depth/recordings/<run> [slam|odom] [rate]   # a recorded run, domain 77, bag clock
tests/tuning/plot_mapping.py                                           # odometry-only vs SLAM figure
```

`slam.launch.py` starts slam_toolbox (async online mapping) with `config/slam_toolbox_depth.yaml`:
slam_toolbox's own defaults, except what the sensor requires (each change is commented there:
scan topic, range limits, 0.2 s between scans, and 0.05 m / 0.05 rad minimum travel instead of
0.5 m / 0.5 rad, because the robot drives ~1 m at 0.05 m/s). It needs `radar/depth/scan` and the
odom -> base_footprint transform, and publishes `/map` and map -> odom. `slam_replay.sh` plays a
recorded run with its clock through `depth_scan` and slam_toolbox, isolated in domain 77 (nothing
reaches the robot), and writes `recordings/slam_replays/<run>/`: `summary.json`, `trajectory.csv`
(odometry and SLAM poses), `map.png` (map with both paths), `map.npy`, logs.

Baseline on the recorded runs (2026-11-18, rate 2): SLAM moves the final pose 0.23-0.43 m and up to
15 degrees away from odometry on 0.6-0.95 m drives (run 10 0.43 m; run 8 0.23 m, 6 deg; run 9
0.25 m, 6 deg; run 7 0.26 m, 15 deg). Odometry is the better estimate: on run 7 the tape put the
travel at 0.70 m, odometry 0.69 m, SLAM 0.52 m. Why: each ray's depth is a range bin (0.173 m), so
from one scan to the next the beams change by a median 5.4 cm (90th percentile 35 cm) while the
robot moved 1 cm (run 7); the scan matcher mostly matches that jitter. The async node is not
deterministic: run 10 replayed twice gave 0.41 m / 8.8 deg and 0.43 m / 0.2 deg.

Odometry-only mapping (`slam_replay.sh <run> odom`, `config/slam_toolbox_depth_odom.yaml`): the
same slam_toolbox with scan matching and loop closing off and every scan inserted, so the radar
builds the map and wheel odometry alone places each scan. On the same runs its maps are fuller and
straighter, and on run 7 it puts the obstacle front at 1.68 m against the tape's 1.69 m (the SLAM
map: 1.53 m). Figure: `recordings/slam_replays/odom_vs_slam.png`. Over ~1 m odometry is nearly
exact; over longer drives its drift (mostly heading) goes into the map, which is what a loop drive
must measure. `base.launch.py` runs odometry without the IMU (`odom_use_imu:=false`).


## Loop test (mapping baseline on a real drive)

```bash
ros2 launch radar_depth_navigation loop.launch.py actuate:=true note:="..."   # terminal 1: base, radar, viewers, recording
ros2 run radar_depth_navigation drive_teleop                                   # terminal 2: you drive
```

`loop.launch.py` runs radar_navigation's base (unmodified), the radar pipeline (`obstacles.launch.py`
with the classical cloud, `depth_scan`, both viewers, the grid in `odom`) and records a bag plus every
raw radar frame to `recordings/<date>_<time>_loop/`. Nothing in it commands the base. `drive_teleop`
is hold-to-drive: hold W (or Up) forward, A/D turn in place, Q/E forward while turning, Space/S stop,
release to stop within 0.6 s (`--hold`); it drives at the watchdog's caps, which `loop.launch.py` sets to
0.20 m/s and 0.35 rad/s (`max_speed`, `max_turn`: the watchdog's absolute limits; `base.launch.py`
alone keeps 0.05 and 0.2; `drive_teleop --speed/--turn` go slower; no reversing).
It publishes `/radar/cmd_vel_safe` and `/radar/enable` at 20 Hz only while a key is held, refuses to
start beside another commander or with the base actuated but unpowered, and shows the odometry pose
and the distance back to the start. There is no automatic obstacle stop: the operator is the safety,
and the radar ignores the 0.45 m in front of it.

Protocol:
1. Clear about 3 x 3 m. Put 2-3 boxes (taller than 0.3 m; the corner reflector works) beside the
   planned loop, at least 0.6 m from the path, where the robot sees them on the way out and back.
2. Tape an L on the floor at the start: one strip along the robot's front edge, one along its left
   side. Measure each box from the start: forward from the front-edge strip, sideways from the robot's
   centre line (left +), and the box's size.
3. Power on. Stop any other launch that holds the radar. Start both terminals; stand still ~10 s.
4. Drive a rectangle with left turns, for example 2 m, 1.5 m, 2 m, 1.5 m, pausing ~3 s after each
   turn; turn until the teleop's heading reads 90, 180, -90, 0. End by driving forward onto the L.
5. Stand still ~10 s, Ctrl+C the teleop, then the launch. Measure how far the two front corners are
   ahead (+) or behind (-) the front strip, and the left side's offset from the side strip.
6. Evaluation (offline): odometry-only and SLAM maps (`slam_replay.sh <run>/bag odom|slam`),
   end-of-loop pose error vs the tape for odometry and SLAM, box positions in each map vs the tape.

**Full specification** of the pipeline from raw radar data to the map, for re-implementation without
the code: [docs/MAPPING_PIPELINE.md](docs/MAPPING_PIPELINE.md).

**Map animation** (for a video of the drive): `tests/tuning/map_animation.py <run>` renders the
odometry-only map being built, scan by scan as the scans arrived, at real speed (30 fps H.264,
1280 px wide, styled like the map figures): map so far, path, robot, the radar's current view, clock.
It writes `<run>/analysis/map_animation.mp4` and `map_animation_sync.json` (when the robot first
moves in the animation, to line it up with the camera video). `--preview SECONDS` saves one frame.
Its mapping follows slam_toolbox's rules: on 2026-11-21 13:27 its final map agrees with the
odometry-only replay to 95 % of occupied cells within one cell.

Wheel odometry skids (2026-11-18 loop: a dragged cable; 155 deg of heading the robot did not turn).
`tests/tuning/imu_odometry_bag.py <run>/bag <run>/bag_imu` rebuilds the odometry from wheel distance
and IMU heading; replay both (`slam_replay.sh <run>/bag_imu odom|slam`, outputs `<run>_imu`).
On that loop the IMU odometry-only map ends 0.21 m from the start (wheel odometry 3.53 m, SLAM on
the IMU odometry 1.40 m): use `odom_use_imu:=true` for drives.

## New model versions

Put each new exported bundle in its own folder in `~/mmwave_depth`, next to the current one.
Check it in the node's Python environment, then select it at launch:

```bash
cd ~/mmwave_depth/<new bundle>
~/mmwave_ros_env/bin/python mmwave_depth.py selftest     # must print SELFTEST PASSED
ros2 launch radar_depth_navigation depth.launch.py bundle:=~/mmwave_depth/<new bundle>
```

The node runs each bundle's own preprocessing (`mmwave_depth.py`) and radar profile. It
refuses a bundle whose `radar_profile.json` differs from the profile in its `model.json`.
To make a new bundle the default, change `bundle` in `launch/depth.launch.py`.
`tests/test_depth.py` checks the ray geometry against every bundle in `~/mmwave_depth`.

## Topics

All are stamped with the radar frame's capture time (host clock at the frame's first UDP
packet) in frame `radar_link`.

| Topic | Type | Content |
| --- | --- | --- |
| `radar/depth/image` | `sensor_msgs/Image` 32FC1, 64 × 128 | Radial distance in metres along each ray; NaN = no return. Row 0 is the top of the view, column 0 its left. |
| `radar/depth/points` | `sensor_msgs/PointCloud2` x, y, z float32 | The same rays as points in `radar_link` (x forward, y left, z up), organized like the image, NaN = no return |
| `radar/depth/info` | `std_msgs/String` JSON, latched | Model, radar profile, ray azimuths/elevations, range bin |
| `radar/depth/status` | `std_msgs/String` JSON, 1 Hz | Radar and depth rates, model time, latency, incomplete and skipped frames, share of rays with a return, median and nearest depth |
| `radar/depth/obstacles` | `sensor_msgs/PointCloud2` x, y, z, doppler float32 | Obstacle points only (step 2), in `radar_link`; doppler is always 0 (the model measures no velocity) |
| `radar/depth/obstacle_labels` | `sensor_msgs/Image` mono8, 64 × 128 | Each ray's filter decision, same stamp as the depth image: 0 obstacle, 1 floor, 2 overhead, 3 far, 4 robot, 5 no return |
| `radar/depth/obstacle_status` | `std_msgs/String` JSON, 1 Hz | Clouds per second, obstacle and published points, share dropped as floor, overhead, far, robot, and the thresholds |
| `radar/depth/scan` | `sensor_msgs/LaserScan`, 128 beams, ±50° | `scan:=true`: nearest obstacle per depth-map column (horizontal range, calibrated); +inf no obstacle, NaN nothing usable |
| `radar/depth/scan_status` | `std_msgs/String` JSON, 1 Hz | `scan:=true`: scans per second, beams with an obstacle, free and unknown per scan, processing time |
| `/radar_front/points`, `/radar_front/occupancy`, `/radar_front/status` | from radar_node | Processed points, the ageing occupancy grid and its health (`radar_navigation`) |
| `radar/classical/points` | `sensor_msgs/PointCloud2` x, y, z, doppler, snr float32 | `classical:=true`: the classical point cloud of the same frames, unorganized, empty clouds included; snr in dB over the range-Doppler median |
| `radar/classical/obstacles`, `/radar_classical/occupancy` | as their depth counterparts | `classical:=true`: its obstacle points (for `stop_source:=classical`) and its own `radar_node` grid |

The rays form an equiangular grid, ±50.4° in azimuth by ±34.2° in elevation, not a pinhole
camera. So the image is not a REP 118 depth image: view it (the browser viewer, RViz, or
`rqt_image_view`), but do not feed it to `depth_image_proc`. Use the points instead. Depth
comes in 0.173 m bins up to 11.1 m.

The model's origin is the training rig's camera, about 4 cm from radar0. That is a quarter
of one depth bin, so the rays start at `radar_link`.

## Measured on the Jetson (2026-11-15, stationary, motors off)

| | |
| --- | --- |
| Radar frames | 20.0 Hz, no incomplete frames (no lost packets) |
| Depth maps | 4.6 Hz; model 216 ms per frame on CUDA (preprocessing about 68 ms on the CPU) |
| Latency | capture to a subscriber: median 294 ms, 264–328 ms |
| Stamps | gaps are whole radar frame periods (49.85 ms) to within 0.3 ms |
| Points | equal the image projected along the published rays to 2.3 µm |
| Empty floor (step 2) | 47% of points are floor, 29% overhead, 1% far, none on the robot; about 1,860 obstacle points per frame (walls, furniture), 1,385 after thinning |
| Obstacle chain | 4.67 Hz; capture to obstacles median 295 ms; radar_node kept every frame, never stale; occupancy 5 Hz |
| Open floor ahead | no occupied cell in 301 replayed and 176 live grids. A later live run had up to 4 cells briefly, likely a person (unconfirmed) |
| CPU (one core = 100%) | radar_depth 46%, radar_node 51%, depth_obstacles 6% |

`tests/test_depth.py` checks the ray geometry offline, including against the bundle's own
`MmwaveDepth.points()`. `tests/test_obstacles.py` checks the filter, including a synthetic
floor with a box seen through the model's ray grid and depth bins.

## Python environment

ROS Humble's Python message bindings are built for numpy 1.x. The model bundle's
environment (`~/mmwave_env`) has numpy 2, which they cannot load. So the node runs in its
own environment, `~/mmwave_ros_env`: a virtual environment that also sees the system's
packages (ROS, pyserial, PyYAML), with numpy 1.26.4, onnxruntime-gpu and xwr installed into
it. The installed `radar_depth` executable is a small wrapper that starts the node with that
Python (`RADAR_DEPTH_PYTHON` overrides it); ROS still comes from the sourced workspace.

How it was made (python3-venv is not installed, so pip comes from the system):

```bash
/usr/bin/python3 -m venv --without-pip --system-site-packages ~/mmwave_ros_env
env -u PYTHONPATH ~/mmwave_ros_env/bin/python -m pip install --upgrade pip
env -u PYTHONPATH ~/mmwave_ros_env/bin/python -m pip install numpy==1.26.4 onnxruntime-gpu==1.24.0 \
    --extra-index-url https://pypi.jetson-ai-lab.io/jp6/cu126/+simple/
env -u PYTHONPATH ~/mmwave_ros_env/bin/python -m pip install --no-deps xwr==0.5.2
env -u PYTHONPATH ~/mmwave_ros_env/bin/python -m pip install beartype==0.23.1 jaxtyping==0.3.7 numpy==1.26.4
```

pip then reports that xwr wants pyfftw, types-pyserial and scipy ≥ 1.10. Those are only
for xwr's own signal processing (`xwr.rsp.numpy`), which nothing here imports; capture needs
numpy, pyserial, beartype and jaxtyping. Keep numpy below 2 in this environment, and never
`pip install --user`, which would affect the system's ROS Python.

Check it with the bundle's selftest, which compares preprocessing and model outputs with the
training cluster's:

```bash
cd ~/mmwave_depth/radar0_default_18h_32835901_step264329
~/mmwave_ros_env/bin/python mmwave_depth.py selftest     # SELFTEST PASSED
```

On 2026-11-15 it passed, with preprocessing 3.96e-4 from the training pipeline (numpy 1.x
computes the FFTs in double precision) and the same speed as `~/mmwave_env`.

## Not verified yet

- **Mounting.** The radar must be mounted like radar0 on the training rig: upright,
  horizontal, facing forward. An object on the robot's left must appear on the left of the
  image, and the floor at the bottom. Check with boxes at tape-measured distances.
- **Depth accuracy** at the robot's height and in its rooms. The model draws the floor as if
  the radar were 0.40 m up; it is 0.19 m (measured). Boxes at tape-measured distances will
  show whether it misplaces real obstacles too. The model
  was trained from the rig's viewpoint; rays it was never supervised on (beyond about 11 m,
  glare) still get a depth.
- **Obstacles near the floor.** Anything lower than `min_height` (0.15 m) is dropped as floor.
- **Near the radar.** The grid shows nothing within `min_depth` (0.45 m) of the radar, even at
  rest; with `min_depth:=0` it does, but then fills with false obstacles whenever the robot moves.
- **Moving.** With `fixed_frame:=odom`, the occupancy needs the drive launch's odometry. The
  model's 0.3 s latency and 4.7 Hz have not been tried with the controller.
- **Approach and stop.** Checked offline (`tests/test_approach.py`, including a closed-loop
  simulation with the measured latencies), software-in-the-loop with the real nodes
  (`tests/sil_approach.py`) and live in monitoring mode on a stationary robot. Not run yet: with the
  base (dry), the box check, floor runs.
