# Engineering progress

Learned-depth navigation: the trained mmWave model's depth maps, from raw radar I/Q,
as ROS 2 perception for the TurtleBot3. Builds on radar_navigation (radar mount, radar
port helpers); kept separate from its radar-only stack.

### 2026-11-15 — Trained depth model as a ROS node (learned path, step 1)
- Direction: navigate on the trained mmWave model's depth maps (raw I/Q -> 64 x 128 radial
  depth) instead of the on-chip point cloud. Plan: (1) ROS node, (2) depth -> obstacles
  (height filter in base_footprint, self-mask, existing ageing occupancy), (3) stationary
  validation with measured boxes incl. mounting/left-right check, (4) approved, supervised
  floor tests, (5) TensorRT export fix and fine-tuning at robot height. This entry is step 1.
- Added radar_navigation/depth: node.py (radar_depth), rays.py (ray grid -> radar_link
  points), bundle.py (runs the bundle's own mmwave_depth.py; refuses a radar profile that
  differs from model.json's training profile), launch/depth.launch.py, scripts/radar_depth
  (wrapper selecting the Python environment). Capture uses xwr 0.5.2 (training capture
  library) with profile A from radar_profile.json; same calibData workaround as the bundle's
  live_depth.py (SDK 03.04 firmware). The node takes the radar port's flock before touching
  hardware; Ctrl+C halts the DCA1000 and reboots the radar. Details: README.md.
- New venv ~/mmwave_ros_env (system site packages; numpy 1.26.4, onnxruntime-gpu 1.24.0,
  xwr 0.5.2 without its DSP deps): ROS messages, onnxruntime CUDA and xwr's C capture path
  load together. Bundle selftest PASSED in it (preprocessing 3.96e-4 from training); bench
  206.8 ms/frame vs 202.8 ms in ~/mmwave_env.
- Ten offline tests added (ray geometry incl. agreement with the bundle's points(), profile
  check, bundle loading). Offline suite 55/55 pass; colcon build passed.
- Live stationary runs (motors off, battery off), 25 s subscriber window: radar 20.0 Hz,
  0 incomplete frames; depth 4.57 Hz, model 216 ms; capture-to-subscriber latency median
  294 ms (264-328); stamp gaps whole frame periods within 0.006; cloud equals image projected
  on the published rays (max 2.3e-6 m, same NaN pattern); mount TF (0.150, 0.060, 0.190) m.
  Port-lock refusal tested; Ctrl+C stop clean twice; radar answered `version` afterwards.
- Scene as seen (uncalibrated): every ray returns; bottom rows ~0.43 m (floor at 0.19 m radar
  height would be 0.34-0.63 m there), top-centre 2.9-3.7 m. Unverified: mounting vs training
  rig (left/right), depth accuracy at robot height. Points include floor/self returns: not
  connected to radar_pipeline (its max_frame_age 0.3 s is also below this latency). No motion.

### 2026-11-15 — Moved into its own package and folder
- At the user's request, all model-based work is now separate from the radar-only
  radar_navigation: new folder ~/mmwave_depth holding the model bundle (moved from ~) and this
  package, radar_depth_navigation (moved from radar_navigation/depth; imports, launch and
  wrapper renamed). Future model versions go in ~/mmwave_depth next to the current bundle.
  ~/mmwave_depth is a colcon workspace layered on ~/radar_integration_ws; the radar mount
  stays radar_navigation's config/radar_mount.yaml (one measured mount for both stacks).
- radar_navigation restored to its state before step 1: setup.py and README.md have the same
  git blob hashes as before (only the uncommitted DCA1000 work differs from HEAD); stale build
  and install links removed; 11 executables, offline suite 45/45 pass.
- Re-verified after the move: this package's 10 tests pass (the bundle cross-check now finds
  every bundle in ~/mmwave_depth); live stationary run from the new launch, 15 s window: depth
  4.59 Hz, radar 20.0 Hz, 0 incomplete frames, latency median 294 ms, cloud = image projection
  (2.4e-6 m), TF and viewer OK; Ctrl+C stop clean, no leftover processes or ports.

### 2026-11-15 — Depth to obstacles and occupancy (step 2), robot on the lab floor
- Robot moved from the table to the floor (battery off, stationary). 60 s empty-floor bag:
  recordings/2026-11-15_empty_floor (279 depth maps, points, info, tf_static); 0 lost frames.
- Finding: the model draws the floor as a flat, temporally steady plane (each floor ray in one
  depth bin in ~100% of frames) about 0.40 m below the radar (implied height d*sin(elevation)
  0.34-0.43 m over rows 7-34 deg down) while the mount is 0.19 m. Either the mount changed
  since 2026-11-08 or the model learned the floor at its training rig's height; config.yaml
  stores no rig height. Operator asked to tape-measure antenna-centre height and the distance
  straight ahead. Nothing within 0.6 m in any frame: no self returns.
- Added obstacles.py (ROS-free: mount transform, per-point reason floor/overhead/far/robot,
  one point per 5 cm voxel), obstacle_node.py (depth_obstacles, system Python) and
  launch/obstacles.launch.py (depth.launch.py + depth_obstacles + radar_navigation's unmodified
  radar_node as /radar_front, max_frame_age 0.6 s). Defaults: 0.10-1.0 m above the floor,
  8 m range, robot outline from the stock Waffle Pi body in canonical base_footprint + 5 cm.
- Offline (recorded frames through obstacles.py and radar_navigation's Filter/Grid): floor
  45-47% of points, overhead 29%, far 1.4%, robot 0; no occupied cell on the open floor ahead
  (x 0.3-2.8 m, y -0.45..1.0 m) in any of 275 frames at min_height 0.05 or 0.10, confirmations
  1 or 2. The in-band points near the robot were all one vertical object at the right edge of
  the view (~0.8 m ahead, 0.65 m right). Thinning: 1886 -> 1330 points/frame, identical grid.
- Bag replay through the ROS chain (sim time, domain 88): 4.57 Hz, 0 open-floor cells in 301
  grids. Live, two runs: 4.65-4.67 Hz, capture-to-obstacles median 295 ms, radar_node took
  every frame (stale 0%), occupancy 5 Hz; open floor empty in 176 grids; in the second run up
  to 4 cells in 7 of 151 grids (a person walking there likely, not confirmed). CPU: radar_depth
  46%, radar_node 51% (62% before thinning), depth_obstacles 6%.
- Fixed: depth_obstacles raised KeyboardInterrupt on a second SIGINT during cleanup; it now
  uses radar_navigation.lifecycle like the other nodes. Clean Ctrl+C of all four nodes after.
- 15 offline tests pass. Next: tape measurements, then boxes at measured distances (left,
  centre, right) to check distance accuracy and left/right orientation (step 3).

### 2026-11-15 — Radar height measured; viewer shows the filter and the occupancy grid
- Operator tape-measured the radar antenna centre at 0.19 m above the floor: radar_mount.yaml
  (0.19 m) is right, so the ~0.40 m floor in the depth maps is the model's own offset (likely
  its training rig's height), not a mount error. The 0.10 m floor cut keeps a ~0.3 m margin.
  Whether real obstacles are also misplaced is the box test's question (step 3).
- New depth_viewer node (viewer_node.py, ROS-free viewer_server.py, web/viewer.html, a copy of
  the bundle's depth_viewer.html; the bundle's own file is unchanged). Adds: top-down points
  coloured by the filter's decision (from the new radar/depth/obstacle_labels, published by
  depth_obstacles with the depth stamp), an occupancy-grid panel around the radar on the same
  scale (radar pose and mount sent with each grid, so odom grids line up too), tiles for the
  floor share and occupied cells, and a decision table. depth.launch.py viewer:=true starts it
  in place of radar_depth's built-in viewer; obstacles.launch.py inherits it.
- Checks: 20 offline tests (store pairing of depth and labels, depth-only fallback, web API);
  the page's JavaScript checked statically (brackets, no duplicate or undefined functions); the
  page itself not rendered here (a headless browser download was not permitted). Bag replay
  through the ROS chain and live run (obstacles.launch.py viewer:=true): frames 4.5 Hz with
  labels (floor 46.6%, obstacles 22.9%), grid 4.9 Hz, 333 occupied cells, radar/mount poses
  present; clean Ctrl+C of all nodes.

### 2026-11-16 — Approach and stop (goal 1): controller, offline and closed-loop checks; no motion
- User's roadmap: (1) slow straight approach that stops at an obstacle; then Nav2 planner with
  odometry (possibly EKF); finally autonomous navigation + SLAM as the demonstration. This entry
  is goal 1's software. The box test (step 3) becomes its first procedure stage.
- Added approach.py (ROS-free: corridor gap, run state machine), approach_node.py
  (depth_approach), approach_go.py (operator hold-to-run enable lease) and
  launch/approach.launch.py: radar_navigation's base.launch.py unmodified (base_watchdog dry
  unless actuate:=true), obstacles.launch.py with occupancy in odom, and depth_approach;
  base:=false runs the gap monitor alone. radar_navigation unchanged.
- Design: per-frame obstacle clouds (not radar_node's accumulated cloud), moved into odom with
  the pose at their capture time and back to the current pose on every 20 Hz tick, so the 0.3 s
  latency is made up for with odometry. Gap = robot front (x 0.20 m) to the nearest point within
  |y| <= 0.26 m. Latched stop at the first of: gap - 0.05 m/s * 0.25 s <= 0.50 m; 1.0 m odometry
  travel (backstop for a missed obstacle); perception older than 0.8 s or odometry older than
  0.3 s; enable released. A run starts only on a fresh press (lease expired >= 1 s before), with
  fresh inputs and the corridor clear beyond 0.80 m; otherwise refused. Commands go on
  /radar/cmd_vel_safe to base_watchdog (its own leases, 0.05 m/s cap). Each run's stop reason,
  gap and travel at the stop, gap at rest (median over frames captured 0.5-2.0 s after the stop)
  and overshoot go to recordings/approach_runs.jsonl.
- Offline: 14 new tests, suite 34/34. Closed-loop simulation with the measured timing (4.5 Hz,
  0.30 s latency, 0.173 m bins, 0.2 s actuation delay): 19 boxes at start gaps 0.90-1.80 m all
  stopped by `obstacle` at true gaps 0.433-0.443 m (half-bin alignment of the 0.50 m threshold),
  overshoot 0.010 m; a missed box stopped by max_travel 0.19 m short of it.
- Software-in-the-loop (tests/sil_approach.py: real depth_approach and approach_go, simulated
  robot and box, domain 89): box: obstacle stop after 0.95 m, true gap 0.44 m, model gap at rest
  0.38 m; missed: max_travel, 0.19 m short; cloud dropout: stale_perception; Ctrl+C on
  approach_go: enable_released after 0.30 m. Last commands zero, nodes exit 0. Found and fixed:
  the rest measurement was cut short when the operator released the lease right after the stop;
  approach_go's summary after Ctrl+C.
- Live, stationary, base not started: approach.launch.py base:=false stopped at radar_depth's
  port check, because the operator's own obstacles.launch.py (domain 30) held the radar; nothing
  was sent to the hardware. A monitoring-only depth_approach was attached to that launch's
  obstacle stream for 20 s (outputs remapped): status 5 Hz, perception age 0.29-0.53 s, gap
  0.81-0.84 m to an object at x 1.03 m, y -0.14 m (about 185 points). Its true distance was not
  measured.
- Not done: the base:=true composition (needs the battery on and enables motor torque), the box
  check, dry and floor runs. Floor runs need the user's approval and supervision. Procedure:
  README.md, "Approach and stop".

### 2026-11-16 — Radar moved to the native front: direction check, frame flip removed
- The radar was remounted (operator): facing the TurtleBot's own forward, just ahead of the left
  wheel, reaching a bit past the front plate, antenna centre 0.19 m high. The code still assumed
  the 2026-11-08 rear mount (half-turns, negated commands and odometry).
- Supervised floor check (tests/direction_check.py: +0.05 m/s on /radar/cmd_vel_safe until 0.10 m
  of odometry, 4 s cap; base.launch.py actuate:=true, domain 86). Old mapping: motors -0.05 m/s,
  moved 0.110 m caster end first; operator confirmed: away from where the radar faces.
- Changed radar_navigation (uncommitted; its own uncommitted DCA1000 files untouched):
  base_coordinates.py gets one switch, RADAR_FACES_NATIVE_REAR = False, making native_command,
  wheels, pose, vectors and covariance the identity; base_frame_adapter.py's two half-turns follow
  it (now identities); tests/test_base_coordinates.py checks the identity and still the old
  mapping with the switch set; config/radar_mount.yaml (0.080, 0.130, 0.190), x and y ESTIMATED
  from the description (+-0.03 m, to be tape-measured), old values kept in
  radar_mount_top_plate_20261108.yaml; docs/BASE_COORDINATES.md marked superseded.
- This package: robot outline (-0.20, 0.09, -0.16, 0.16) in stock axes (front plate 0.069 m plus
  the radar's overhang, estimated), so the approach gap is measured from x 0.09 m;
  test_obstacles and sil_approach use the new mount. Suites: radar_navigation 46/46, this 34/34.
- Re-check after the change: TF odom -> native_odom and native_base_footprint -> base_footprint
  identity; motors +0.05 m/s, moved +0.110 m toward the stock front (where the radar faces),
  native and canonical odometry equal (+0.1103 m), heading change -0.04 deg. Records:
  recordings/2026-11-16_direction_check/. Base stopped cleanly, OpenCR port free after each run.
- Invalidated by the move: the empty-floor recording and its floor/obstacle statistics; the model's
  floor offset should be re-checked from the new position. Next: tape-measure x/y, then the box
  check (approach.launch.py base:=false).
- Operator confirmed the post-fix run moved toward where the radar faces, and measured the mount:
  antenna centre ~0.10 m ahead of the wheel axle, ~0.07 m left of the wheels' midpoint, 0.19 m
  high. radar_mount.yaml is now (0.100, 0.070, 0.190), replacing the estimate. The robot's front
  edge (obstacles.FOOTPRINT x_max, the approach gap's origin) is 0.11 m. radar_navigation's
  tests_ros/test_system.py and scripts/smoke_stationary.py no longer hard-code (0.15, 0.06, 0.19):
  they read config/radar_mount.yaml. Suites: radar_navigation 46/46 offline, test_system 2/2
  (emulated radar, domain 84); this package 34/34.

### 2026-11-16 — First approach runs on the floor: early stops from single-frame model bursts
- Box check (approach.launch.py base:=false, corner reflector "~1 m" ahead): gap 0.89-0.90 m to
  the nearest corridor point (x 1.006, y -0.036), bulk of the face at x 1.126; floor drawn at
  z -0.13 m (implied radar height 0.32 m vs 0.19, smaller offset than the old mount's); rays 45%
  floor, 38% obstacle, 17% overhead. After a restart the same reflector read 1.05-1.06 m: it sits
  near a depth-bin edge (radar range ~1.04 m), so a restart can move it one bin.
- Run 1 (actuate:=true, max_travel 0.6 m, min_height 0.10; bag recordings/2026-11-16_approach_run1):
  started at gap 1.05 m, stopped after 0.022 m (0.6 s) on a gap of 0.15 m. The first frame captured
  after the wheels turned had 1274 rays at the model's shortest depth (0.259 m), 529 in the
  corridor (z 0.10-0.19). After the stop, low returns (z 0.10-0.14) at the right edge of the view
  persisted in 344 of 359 frames at rest; gone after the operator changed something at the robot.
- Run 2 (min_height 0.15; bag ..._approach_run2): stopped after 0.053 m (1.3 s) on a gap of 0.20 m;
  at rest the gap was 1.05 m again. Frames while moving: +0.48 s 756 shortest-depth rays,
  +0.93 s 272 (386 corridor points, z up to 0.24) -> stop; frames before, between and after: 0.
  Before both starts: 0 such rays in 364 frames at rest.
- Finding: while the robot moves, the model now and then fills single frames with false returns at
  its shortest depth (likely vibration at the jerky motor start, not verified; a lifted-wheel run
  would separate it from ego-motion).
- Fix: depth_approach keeps the last 3 frames (each moved to the current pose) and acts on the gap
  2 of them agree on (approach.confirmed_gap; parameters confirm_frames, window_frames). Costs one
  frame (0.22 s, ~1 cm). approach.launch.py defaults min_height to 0.15. Replaying both runs'
  recorded frames: smallest 2-of-3 gap 0.993 / 1.022 m (no stop), single-frame 0.325 / 0.216 m.
  Simulation: with a burst in every third frame the old rule stops after 0.077 m, 2-of-3 drives on
  and stops for the box (true gap 0.565-0.583 m over 19 distances; 0.425-0.435 without bursts).
  SIL with the real node: obstacle stops, true gap 0.46 m. Suite 36/36.
- Run 3 (2-of-3, min_height 0.15; bag ..._approach_run3): drove 0.212 m in 4.5 s, then stopped on a
  confirmed gap of 0.34 m (frames +3.91 s and +4.11 s, depth steps 1 and 2); at rest the reflector
  read 0.86 m again. Per-frame depth histogram: at rest 0 rays at steps 1-2; moving, every frame
  had 0-1200 rays at step 1 and 800-1550 at step 2 (mostly floor, labelled out), while the
  reflector was tracked correctly at steps 5-6 (per-frame gap 1.03 -> 0.85 m over the 0.21 m).
  Odometry speed swings 0.04-0.065 m/s at a 0.05 m/s command (jerky start/velocity control).
- Fix 2: depth_approach ignores returns within min_depth = 0.45 m of the radar (approach.beyond;
  steps 1-2), and stop_gap is 0.60 m, so it stops when the obstacle reaches step 3 (0.61 m), a full
  step before the ignored zone. Blind to anything appearing within ~0.35 m of the front while
  moving. Replaying runs 1-3 (0.15 cut, min_depth 0.45, 2-of-3, threshold 0.6125 m): smallest
  confirmed gaps 0.993 / 1.022 / 0.838 m (the reflector), no false stop; single-frame minima
  0.48-0.50 m (isolated step-3 false points), so 2-of-3 is still needed. SIL: box -> obstacle stop
  at true gap 0.64 m; missed -> max_travel. Suite 37/37.
- Run 4 (min_depth 0.45, stop_gap 0.60, max_travel 0.70; reflector at 1.07-1.10 m; bag
  ..._approach_run4): stopped after 0.072 m (1.6 s) on a confirmed gap of 0.50 m. The two frames
  (+1.03 s, +1.23 s) had the largest bursts yet (1564 and 2253 rays at step 1) and spilled 7-8
  corridor points into steps 3-4 (0.61-0.78 m), right side, z 0.15-0.24. At rest the reflector read
  1.02 m. New: after the stop, step 2 stayed at 490-750 rays for seconds at rest (run 3: fading over
  ~1 s; before every start: 0). Hypothesis: mechanical vibration of the radar mount, excited by the
  jerky velocity control (odometry 0.04-0.065 m/s at 0.05) and ringing after the stop. Not yet
  tested; filter tuning stopped here pending a diagnostic.
- Vibration check (base:=false, no motors; operator in 20 s phases; per-frame ray counts at depth
  steps 1/2 in recordings/2026-11-16_vibration_check/phases.jsonl): still 0/0 max step-1 rays;
  tapping the radar mount max 8; rocking the chassis max 4; still again 0. Driving produced
  hundreds to 2253. Hand-induced shaking does not reproduce the bursts, so plain mount wobble is
  unlikely. Step 2 at rest is now 150-250 rays (new robot position), in every phase. Remaining:
  motor-driven (electrical noise / motor vibration) vs ego-motion; next test: wheels spinning with
  the robot lifted.
- Lifted-wheel check (robot on a stand; base.launch.py actuate:=true + depth.launch.py, no
  controller; tests/direction_check.py --wheels-lifted-confirmed: 12 s at +0.05 m/s, 240 commands,
  0.598 m wheel odometry; recordings/2026-11-16_lifted_wheels): step-1 rays max 53 (still, motors
  holding), max 10 (wheels spinning, 0 frames > 100), max 0 (still). Motors, motor current and
  motor vibration are ruled out: the bursts need the radar to move through the scene.
- Likely mechanism (not yet proven): the profile's Doppler resolution is 0.079 m/s, so at 0.05 m/s
  (0.04-0.065 measured) the static scene shifts by ~0.6 of a Doppler bin; the bundle's
  preprocessing uses no window, so the strong near-floor return, exactly in the zero-Doppler bin at
  rest, leaks across all Doppler bins, which the model draws as near objects. Fits: clean at rest,
  with lifted wheels and with hand tapping; worst at the shortest ranges; bursts following the
  speed swings. Options: stop-and-go (decide on frames captured at rest), ego-motion Doppler
  compensation of the raw chirps from odometry before the model, fine-tuning on moving data.

### 2026-11-16 — Ego-motion Doppler compensation in radar_depth (implemented, not yet tried live)
- ego_doppler.py (ROS-free): ChirpTiming from the bundle's radar_profile.json (125 us chirps,
  3 TX, 64 loops; lambda = 2*64*375us*0.0789 m/s = 3.789 mm); compensate() multiplies chirp k
  (sent t_k after the first) by exp(+j 4 pi v t_k / lambda), removing the robot's own forward
  motion from static scenery (exact straight ahead, residual v(1 - cos theta) elsewhere);
  speed_at() picks the odometry speed nearest the frame's capture time.
- node.py (radar_depth): parameters ego_doppler (default false), ego_doppler_sign, odom_topic,
  record_raw (saves each raw frame the model uses with its time and speed). With ego_doppler on:
  raw frame -> the bundle's iq_from_iiqq -> compensate -> model.predict (which takes complex I/Q
  unchanged). No odometry within 0.2 s: the frame goes through uncorrected and is counted. Status
  adds ego_doppler, compensated, uncompensated, speed_mps. depth.launch.py: ego_doppler, record_raw.
- tests/test_ego_doppler.py (5): synthetic static target, radar at 0.05 m/s: share of its energy in
  the zero-Doppler bin 1.000 at rest, 0.194 moving, 0.999 corrected, 0.037 with the wrong sign;
  floor point 39 deg below the boresight 0.404 -> 0.944; at speed 0 the model input equals the
  bundle's own preprocessing bit for bit. Suite 42/42.

### 2026-11-16 — Occupancy grid: false obstacles while moving filtered (near zone, 2 confirmations)
- Operator report with viewer screenshots: while the robot moves, the top-down view and the
  occupancy grid fill with obstacles right in front of the radar (floor share 35%, nearest return
  0.26 m, 252 occupied cells); at rest they go (43%, 0.60 m, 142 cells). Same model bursts as in
  the approach runs; only depth_approach had been protected (min_depth, 2-of-3 frames).
- Offline on approach runs 1-4 (38 moving frames; empty zone = 0-0.60 m ahead of the radar,
  |lateral| <= 0.30 m; reflector >= 0.85 m): obstacles.launch.py's old defaults (floor 0.10,
  confirmations 1) put false cells in that zone in 50-100% of moving frames (up to 17 cells);
  floor 0.15 alone 50-100% (up to 6); floor 0.15 + ignore within 0.45 m + confirmations 2: none
  in runs 1-3, at most 1 cell in 3 of run 4's 8 moving frames. At rest clean; reflector kept.
- Change: obstacles.py mark_near() relabels would-be obstacles within min_depth of the radar as a
  new reason 'near' (appended to REASONS, so older labels keep their values); depth_obstacles
  parameter min_depth (default 0.45, 0 = off) and its status/X-Filter thresholds; the viewer
  legend and tooltips name the zone. obstacles.launch.py defaults: min_height 0.15 (was 0.10),
  min_depth 0.45 (new; the same argument as approach.launch.py's, so both ignore one zone),
  confirmations 2 (was 1). Comments in approach.launch.py updated; its behaviour is unchanged.
- ROS-chain replay (new depth_obstacles + radar_node, odom frame, sim time) vs the grids recorded
  live: run 3 moving grids with false cells ahead 61% -> 0%, run 4 38% (up to 6) -> 25% (at most
  1 cell); at rest 1% -> 0-1% (at most 1 cell); reflector present as before. Viewer replay of run
  4's motion: up to 342 rays per frame marked near, X-Filter "0.15 1.00 8.0 0.45".
- Costs: nothing within 0.45 m of the radar in the grid, even at rest; obstacles under 0.15 m
  dropped; new obstacles one frame later. Root cause untouched: ego_doppler (radar_depth) not yet
  tried live. Suite 43/43.
- Lifted-wheel check with ego_doppler:=true (robot on a stand, wheels spinning 12 s at 0.05 m/s,
  odometry 0.042 m/s median; recordings/2026-11-16_lifted_wheels_ego_on): the correction, applied
  to a radar that is not moving, injects a ~0.5-bin Doppler shift into a static scene. Step-1 rays
  median 371, max 1174, 48 of 48 frames > 100 (correction off, same test earlier: max 10, 0 frames).
  Still before/after: max 10 / 0. Confirms that a sub-bin Doppler shift alone, with no motion or
  vibration, produces the false near returns, and that the correction is live at the right size.
  The sign is not tested by this (either sign shifts); next: a floor run with it on.
- Run 5 (approach.launch.py actuate:=true ego_doppler:=true max_travel 0.7, filters on; bag
  recordings/2026-11-16_approach_run5_ego, raw frames raw_frames/): started at gap 0.96 m, drove
  0.423 m in 8.7 s and stopped for the reflector (confirmed gap 0.47 m at the decision, late vs
  0.6125; model gap at rest 0.54 m; overshoot 0.008 m). First approach to reach the obstacle.
- But the correction made the bursts worse. Offline on the 36 frames recorded while moving
  (0.051 m/s): step-1 rays median 1106 uncorrected, 1587 with sign +1, 1375 with sign -1 (at rest 0).
  Share of near-range (0.17-0.52 m) energy in the zero-Doppler bin: 0.993 at rest, 0.965 moving
  uncorrected, 0.246 / 0.206 corrected. So near-range energy is dominated by returns fixed to the
  radar (TX-RX leakage, the robot's own structure), which a global correction pushes off zero; only
  a few percent comes from the scene smearing, and the model reacts to that. The floor-smear
  mechanism was only part of the story; range cannot separate the two. ego_doppler stays off by
  default. Options: stop-and-go, keep the filters (run 5 succeeded with them), fine-tuning on
  moving data from this robot (the real fix).
- Run 5 ground truth: operator tape, radar board front to the reflector = 0.70 m; model gap at rest
  0.54 m (from the robot front x 0.11 m, about the board front). The model's nearest corridor point
  reads 0.16 m short, about one depth bin (0.173 m), the same bias as the box check's nearest point
  (~0.1 m short of the face). Target stop gap 0.60 m: it stopped 0.70 m away, on the safe side.

### 2026-11-16 — Tuning the motion correction on recorded moving frames; run 6; occupancy grid while driving
- Offline (tune.py / tune2.py in the session scratchpad; recorded raw frames of run 5): a
  background-preserving correction, B + (iq - B) * ramp with B the radar-fixed part averaged over
  the other moving frames, confirms the sign (+1: near-range zero-Doppler share 0.965 -> 0.987, rest
  0.993; -1: 0.947) but only halves the model's bursts (median 1106 -> ~690 shortest-step rays).
  A near-range Doppler notch (attenuate non-zero Doppler below a range, via range/Doppler FFTs and
  back) works: below 0.78-0.91 m x0.1 the bursts fall to median 0 (0/36 frames > 100) with the
  reflector tracked to 0.03-0.05 m; below 0.52-0.65 m it fails; x0.3 is too weak. Applied at rest it
  creates false returns (up to 418 rays), so it acts only while odometry > 0.01 m/s.
- radar_depth: motion_notch_m (+ motion_notch_attenuation 0.1, motion_notch_min_speed 0.01),
  ego_doppler.near_doppler_notch, range_bin_m; status reports notched frames; record_raw marks them.
  Test added (zero Doppler and ranges beyond the cut untouched, x0.1 amplitude). Suite 44/44.
- Run 6 (actuate, motion_notch_m 0.91, max_travel 0.95, wide obstacle; bag + raw frames
  recordings/2026-11-16_approach_run6_notch): started at gap 1.30 m, drove 0.732 m in 14.9 s,
  stopped for the obstacle with the confirmed gap 0.61 m at the decision (on time, threshold
  0.6125), model gap at rest 0.53 m, overshoot 0.008 m. Bursts: clean for the first 8 s; with the
  obstacle within ~0.9 m and AT REST after the stop (no motion, no notch) the model drew the near
  floor (23-34 deg below the boresight, all azimuths) at 0.26 m, ~729 rays/frame. Those are below
  the floor cut and inside min_depth, so neither the controller nor the grid used them.
- Occupancy grid (recorded live, 5 Hz): no occupied corridor cell within 0.45 m of the front before
  or after the drive, at most 1 in 5 of 73 grids while driving; but the nearest corridor cell was a
  median 0.30 m nearer than the obstacle while driving (37 grids > 0.25 m too near; worst 0.50 m),
  right again at rest (1.34 m before, 0.60 m after = 1.34 - 0.74). The controller was not fooled
  (2-of-3); the grid keeps single-frame false returns for 1.5 s. Figure + table:
  occupancy_run6.png/.csv.
- Grid replay (grid_replay.py: recorded raw frames -> model -> the live obstacle filter ->
  radar_navigation.core Filter/Grid at odometry poses; faithful: the live setting reproduces the
  live error). Median error while driving / grids > 0.25 m too near: run 5: no notch + 1
  confirmation -0.40 m 26/33, 0.91 m + 2 -0.10 m 0/33, 1.04 m + 2 0.00 m 0/33; run 6: -0.50 m
  51/61, -0.30 m 34/61, -0.20 m 18/61 (1.30 m: no better). Note: obstacles.launch.py's
  confirmations default was already 2 (edited 16:14), so run 6 ran with 2. Figure + table:
  grid_tuning_runs5_6.png/.csv. approach.launch.py now defaults motion_notch_m to 1.04.
- Remaining: on the wide obstacle the grid still reads ~0.2 m too near while driving (cautious
  side); the model's at-rest bias (~0.1-0.16 m short) comes on top. Not yet run live with 1.04 m.

### 2026-11-16 — Run 7, range calibration, near-zone limits, obstacle avoidance (software)
- Run 7 (notch 1.04 m default, max_travel 0.9; recordings/2026-11-16_approach_run7): drove 0.683 m
  in 13.8 s, stopped on a confirmed 0.48 m (model distances). Tape: ~1.6 m at the start, 0.90 m at
  the stop. At rest before the start the 1.19 m reading came from a small high object at the
  corridor's right edge (z 0.65-0.99 m); the obstacle itself sat at ~1.40-1.45 m. The stop was set
  off by 39 points at the corridor's right edge (y -0.25, 0.42 m) while the obstacle was at
  0.65-0.95 m; that object later left the vertical view. At rest after the stop: 0.76 m (tape 0.90).
- Range calibration: tape vs model on the obstacle, -0.17/-0.16 m (run 5), ~-0.15 to -0.2/-0.14 m
  (run 7), 0.7-1.6 m. depth_obstacles gets range_offset (default 0.15 in obstacles.launch.py):
  obstacles.push_out moves published points out along their rays after the filter decisions.
  approach.launch.py: range_offset declared there too; stop_gap auto = 0.60 + range_offset (0.75 m
  true), start_gap auto = stop_gap + 0.20; a smaller stop_gap is refused (the obstacle would reach
  the ignored near zone before the stop).
- Stopping closer (tests/tuning/zone_eval.py, notch 1.04): min_depth 0.35/0.30 m gives 15 confirmed
  false near readings on run 6 (0.45 m: 4), 0 on runs 5 and 7; at rest near the wide obstacle the
  corridor gap with a 0.30/0.20 m zone is 0.30/0.18 m against a real 0.56 m. So no smaller zone and no
  at-rest creep: the closest dependable stop while the near field is this unreliable is ~0.75 m.
- Avoidance (approach.py, approach_node.py, approach_go.py, approach.launch.py avoid:=true): after
  the obstacle stop: settle 1.5 s, plan (choose_heading: smallest turn of 15-60 deg each way whose
  +-0.36 m corridor is clear for avoid_clear 1.0 m; ties away from the obstacle mass; refuse if a
  point is within 0.40 m of the turning centre), turn in place at 0.2 rad/s by odometry (easing off
  turn_rate * reaction early), settle, check the new corridor (2-of-3) is clear for 1.0 m, drive
  avoid_distance 0.6 m with the stop rule ('avoided'). States settling/turning/escaping; approach_go
  holds the lease through them. radar_depth's motion notch now also triggers on yaw rate
  (|v| + 0.15 |w|), and record_raw logs the actual notch decision.
- Tests: test_avoid.py (12: push_out, choose_heading incl. mirror and tie, kinematic closed loop:
  'avoided' with 0.27 m clearance, boxed in, too close to turn, someone stepping into the new
  heading -> 'blocked_after_turn', lease release while turning, settings). Suite 56/56.
  SIL (tests/sil_avoid.py, real nodes, 2-D world, FOV, depth steps, latency, 0.2 s actuation
  delay): right block -> +40 deg, turned 39.5 deg, 'avoided', 0.34 m clearance; left block -> -40
  deg, 'avoided'; walls all round -> 'no_free_side'. Approach stop 0.74 m (target 0.75).
- Not yet on the robot. The radar's left/right orientation is unverified (a mirrored view would turn
  toward the obstacle and then stop at the check).

### 2026-11-16 — First avoidance runs on the robot (runs 8-10): verified escape hops, avoid from here, avoid_side
- Scene: corner reflector with the AprilTag board, a paper roll to its right; open floor to the
  right of the robot, the room's wall further to the left (operator photo). approach.launch.py
  actuate:=true avoid:=true (stop_gap auto 0.75 m, range_offset 0.15, notch 1.04 m); bags with
  the occupancy grid and raw frames in recordings/2026-11-16_avoid_run8, _run9, _run10.
- Run 8 (start 1.50 m calibrated, tape ~1.6 m): approach 0.888 m in 18.0 s, stopped at 0.761 m
  (target 0.75). Plan from frames at rest: right turns -15..-60 deg blocked (0.58-0.69 m), left
  clear from +30 deg (1.58-1.77 m), chose +30; turned 29.6 deg; check: new heading clear 1.76 m.
  The escape, then one leg with the moving stop rule, stopped after 0.035 m on a confirmed 0.59 m;
  at rest straight after: 1.77 m clear. Offline on its raw frames: every frame captured while
  escaping was notched (from +0.29 s, after the 0.2 s actuation delay: not an odometry lag), yet
  each had 148-257 corridor points at a fixed 0.60-0.62 m (y -0.14..+0.26, z 0.21-0.61) while the
  obstacle stayed beside the path (y -0.26..-0.8, x >= 0.66 m) as in the frames at rest: right
  beside a strong obstacle, the moving view fills the corridor with a phantom band at the nearest
  visible distance (just outside min_depth); no moving stop rule can work there.
- Fix: verified escape hops (approach._escape, escape_hop 0.3 m): each hop starts only after the
  view at rest shows the corridor clear for the hop + stop_gap (else 'obstacle'); moving detections
  are ignored during a hop; something stepping in during a hop is caught at the next recheck.
  Tests: a phantom band during the escape no longer stops it; an obstacle stepping in after the
  first hop gives 'obstacle' at the recheck.
- Run 9 (start 1.49 m): approach 0.895 m in 18.15 s, stopped at 0.761 m. Plan: right -15..-60
  0.61-0.70 m, left +15/+20 0.60 m, +30..+60 0.88-0.94 m (< avoid_clear 1.0 m): 'no_free_side',
  no turn (safe). The same left headings read 1.58-1.77 m in run 8 from about the same spot; the
  operator saw nothing there. Cause not established (placement, the left wall, a model error).
- Avoid from here (approach.py, IDLE press): with avoid, a press while the corridor gap is within
  start_gap skips the approach and starts at settle + plan (no forward motion before the turn);
  without avoid it is still refused. README warns: nothing within ~0.6 m of the front is visible
  (the ignored near zone), so never start a run with something that close.
- Run 10 (avoid from here at 0.65-0.67 m): plan: right -15..-60 0.61-0.88 m, left +30..+60
  1.42-1.59 m, chose +30; turned 29.4 deg; check 1.60 m; hop 1, recheck 1.595 m, hop 2: escaped
  0.602 m, 'avoided', 19.6 s in all. First complete avoidance on the robot. In the photo the
  reflector sits slightly right of the robot's centre line and the roll further right, so left
  was the smaller clear turn; the radar's left/right agrees with the scene.
- The operator asked for right turns (the right is open floor). avoid_side (auto|left|right,
  launch arg): a forced side considers only that side, up to 90 deg (beyond the radar's +-50 deg:
  the check after the turn decides). The turn deadline is now |turn| / turn_rate + turn_timeout
  (4 s) instead of a fixed 8 s, so 90 deg turns (7.9 s) fit. Kinematic test: obstacle mass to the
  right, forced right: -60 deg chosen, -57.3 turned, 0.25 m clearance, 'avoided'. Not yet run on
  the robot. Suite 60/60. Launch stopped after run 10; radar and OpenCR ports free.

### 2026-11-17 — Occupancy grid while driving: learned depth vs a radar point cloud (offline)
- Question: is the grid built from the radar's own point cloud also full of phantoms while moving?
  The robot stayed put (operator's request), so it was answered offline on the raw frames recorded
  during the approach legs of runs 8 and 9 (same scene, 0.05 m/s, ~0.9 m each), with the odometry
  of their bags: tests/tuning/classical_cloud.py emulates the AWR1843 demo firmware's chain on those
  frames (Hann-windowed range and Doppler FFTs, CFAR range CASO 8/4 at 15 dB and Doppler CA 4/2
  cyclic at 15 dB as in config/awr1843_profile.cfg, peak grouping, +-1 m/s, TDM phase compensation,
  azimuth FFT over the 8-element row, elevation from the TX1 row). Checked at rest before run 9: the
  strongest detection (62 dB, every frame) sits 1.78 m ahead of the front, 0.10 m right: the corner
  reflector (tape 1.6 m to its front edges, inner corner deeper), on the same side as in the photo;
  the elevation sign was flipped so it sits at the floor (z -0.04 m). About 7 detections per frame.
- compare_sources.py feeds both through radar_navigation.core Filter/Grid at the capture poses:
  the learned depth as live (notch, floor 0.15, near zone 0.45, +0.15 m, confirmations 2) and the
  point cloud as radar_navigation's live on-chip pipeline (no floor cut, z -0.2..1.5 m,
  confirmations 1; also with only 16 loops, Doppler ~0.32 m/s). While driving (73 grids per run):
  learned depth: phantom cells in the free floor between robot and obstacle (|y| <= 0.6 m) in 62/73
  and 53/73 grids (median 2 / 1, max 5 / 12; at rest 0); emulated point cloud, 64 or 16 loops: 0 in
  all 146 grids, at rest 0. All three saw the obstacle within 0.3 m of odometry's expectation in
  73/73 grids (nearest corridor cell vs expected: depth 0.00 / 0.00 m, point cloud +0.10 / 0.00 m).
  Clean with 64 loops too, so not the coarse Doppler: the windowed FFTs (sidelobes ~30 dB down vs 13)
  and CFAR's local threshold ignore the faint motion smear the model reacts to. The price: ~7 points
  per frame against ~1000, so only strong reflectors (the corner reflector) are certain to show.
  Figure + table: recordings/2026-11-17_grid_comparison/grid_model_vs_pointcloud.png/.csv.
- Not the firmware's own output, and its own profile differs (16 loops, 10 Hz). The real A/B is
  scripted for the floor: tests/tuning/run_drive_compare.sh onchip|depth CLEAR_AHEAD (radar
  firmware cloud via radar_navigation drive.launch.py controller:=false, or the learned depth),
  each with the same supervised straight drive (tests/direction_check.py --straight-confirmed:
  at most min(1.0, clear ahead - 0.6) m) and scored by compare_grids.py. Not run yet.

### 2026-11-17 — Classical point cloud live beside the learned depth; first stop run blocked (base power off)
- Option (b) of the hybrid question: `radar_depth` computes the classical point cloud itself, from
  the same raw frames, in its own thread (`classical.py`, moved from tests/tuning; elevation sign
  -1 by default). `classical:=true` publishes radar/classical/points (x, y, z, doppler, snr) and
  adds radar_node /radar_classical (radar_navigation's filter, confirmations 1) and
  classical_obstacles (floor cut -0.2 m, no offset, near zone 0.20 m) -> radar/classical/obstacles.
  `approach.launch.py stop_source:=classical` stops on that. Cost: offline the model went from 211
  to 224 ms a map with the cloud at 10 Hz beside it; live 20 Hz, 36 ms a cloud, latency ~99 ms,
  0 incomplete frames, depth still 5 Hz. Tests: synthetic targets (range, side, noise, 16 loops)
  and both consumers reading the messages (radar_node's decode_cloud, cloud_xyz), empty included.
- Stationary live check, robot on the floor, corner reflector moved in front of it: the classical
  cloud saw it in 298/298 frames, 51 dB, 1.92 m from the robot's front (its inner corner), y +0.13 m;
  a floor-bounce ghost 0.13 m deeper and 0.49 m under the floor; the robot's own structure at 0.09 m
  from the radar (dropped by the near zone); something 0.71 m to the right, 0.36 m ahead (outside
  the corridor). The learned depth: corridor gap 1.87 m in 64/64 maps. On runs 8-10 the reflector's
  height estimate stays at the floor (median -0.01..+0.01 m; 4 of ~1200 single frames below -0.2 m,
  which 2-of-3 confirmation absorbs). recordings/2026-11-17_stop_compare/stationary_check.json.
- Run A (stop on the classical cloud, stop_gap 0.78 = 0.60 + 0.18 inner-corner offset, max_travel
  1.3): the robot did not move. base_watchdog reported hardware_not_ready throughout: the OpenCR's
  /sensor_state read battery 0.05 V, torque off (robot power off; the OpenCR runs on USB). The run
  stayed "driving" at 0.000 m for 209 s until released. Kept as a 3.5 min stationary record of both
  sources: recordings/2026-11-17_stop_classical_171142 (approach_runs.jsonl: enable_released).
- Fixes from it: approach.py `base_not_moving` (less than 0.01 m of progress in 3 s while commanding
  motion ends the run, latched), so a late power-on cannot start an old run; approach_go refuses
  to start with actuate on unless base_watchdog reports the hardware ready, naming battery and
  torque; run_stop_compare.sh / run_drive_compare.sh: `set -m` (bash started their background jobs
  with SIGINT ignored, so cleanup could not stop the launch; its nodes were stopped one by one by
  PID) and colcon's setup sourced under `set +u`. Verified live: the refusal with the power off;
  a dry run ended by base_not_moving after 3.0 s (approach_runs.jsonl 17:28:54: a check, not a
  floor run). Suite 67/67.


### 2026-11-18 — SLAM baseline, step 1: the depth as a laser scan (`depth_scan`)
- Goal (operator, 2026-11-18): a SLAM baseline from the learned depth with an existing library used
  as is, to measure and then improve; later fused with a simpler avoidance controller on the
  on-chip point cloud. slam_toolbox and cartographer_ros are installed; both take a planar scan.
- `scan.py` + `scan_node.py` (`depth_scan`, `obstacles.launch.py scan:=true`, default off):
  radar/depth/points -> radar/depth/scan, one beam per depth-map column (128, +-50 deg), the
  nearest obstacle under depth_obstacles' own classify/mark_near/push_out and thresholds; REP 117
  +inf (observed, no obstacle) and NaN (nothing usable). Beam layout from the bundle's model.json.
- Tests: 11 in tests/test_scan.py (beam order and angles, column rays share one heading, synthetic
  floor + box scene, low box = floor, near zone, calibration, unknown columns). Suite 78/78 in both
  Pythons.
- Replay in ROS domain 77: stationary 2026-11-17 record (x4) and avoid run 10 (x2), 1879 scans
  paired by stamp with the recorded obstacle clouds: 0 obstacle points nearer than their beam;
  corridor gap identical to all kept points (0.00 mm, 529/529 run-10 frames). Side finding: the
  voxel-thinned radar/depth/obstacles reads the corridor gap up to 0.14 m farther in 15/528 run-10
  frames (a 5 cm voxel's kept point can sit just outside the corridor edge), which depth_approach
  uses; not changed. Every beam saw an obstacle in every frame (lab walls within 8 m).
- Next: step 2, slam_toolbox on the recorded runs with /odom (plumbing only: short straight runs).
- Scan viewer (`scan_viewer`, web/scan_viewer.html; `scan_viewer:=true`, port 8766): newest scan
  top-down, hover/keyboard readout, table view; the depth viewer's tokens (obstacle = series-1,
  unknown = muted + dashed, free = neutral fill; validator: CVD dE 15.9, contrast >= 3:1 both modes).
  Checked by replaying run 10 in domain 77: API 200/204, the page's script run in Node against the
  live server with a stub DOM (tiles, hover = the nearest beam, arrows, 128-row table, buttons,
  pause; all dots on the canvas). No browser here to look at it. Suite 79/79.

### 2026-11-18 — SLAM baseline, step 2: slam_toolbox on the recorded runs (plumbing + first numbers)
- `launch/slam.launch.py` + `config/slam_toolbox_depth.yaml` (slam_toolbox defaults; changed only:
  scan topic, laser range 0.06-8.1 m, minimum_time_interval 0.2 s, minimum travel 0.05 m / 0.05 rad,
  map_update_interval 2 s, interactive mode off). `tests/tuning/slam_replay.sh` + `slam_record.py`:
  a bag with its clock through depth_scan and slam_toolbox in domain 77; map, odometry and SLAM
  trajectories (map -> odom composed with odom -> base_footprint), summary, map.png.
- The bags carry odom -> native_odom -> native_base_footprint -> base_footprint -> radar_link;
  slam_toolbox registers the scan as a 128-beam "Custom Described Lidar", no errors.
- Results (rate 2; recordings/slam_replays/): final SLAM pose vs odometry
  | run | odometry path / turn | SLAM - odometry, final (max) |
  | avoid 10 | 0.62 m / 34 deg | 0.43 m, 0.2 deg (0.43 m, 3.4 deg) |
  | avoid 8 | 0.95 m / 34 deg | 0.23 m, 6.2 deg (0.39 m, 20.8 deg) |
  | avoid 9 | 0.91 m / 4 deg | 0.25 m, 5.6 deg (0.31 m, 12.6 deg) |
  | approach 7 | 0.69 m / 4 deg | 0.26 m, 15.2 deg (0.29 m, 15.4 deg) |
  Run 7's tape says 0.70 m of travel, odometry 0.69 m, SLAM 0.52 m: SLAM degrades odometry here.
  The SLAM path zigzags around the straight odometry path. Run 10 replayed twice: 0.41 m / 8.8 deg
  and 0.43 m / 0.2 deg (async node, not deterministic): compare variants over several replays.
- Diagnosis: each ray's depth is the first occupied range bin (0.1728 m; run 10 has 18 distinct
  values, run 7 29). The scan's beam ranges are finer (4372 distinct in run 7: 64 elevations x cos),
  but jittery: while the robot moved 1 cm per scan, 15% of beams were unchanged and the rest
  changed by a median 5.4 cm (10th pct 0.9 cm, 90th 35 cm); the straight-ahead beam follows the
  approach in 10-17 cm plateaus and drops and scatters +-4 cm at rest.
- Improvement leads: sub-bin depth from the model's occupancy logits (where the logit crosses 0
  between the last free and first occupied bin); match scans farther apart (minimum travel >= one
  bin) and lean on odometry (variance penalties); a longer drive with a loop (step 3) to measure.
- Odometry-only mapping ("mapping with known poses"): config/slam_toolbox_depth_odom.yaml (scan
  matching and loop closing off, minimum travel 0, so every scan at <= 5 Hz is inserted at its
  odometry pose); slam_replay.sh now takes a variant (slam | odom) and writes
  recordings/slam_replays/<run>/<variant>/. tests/tuning/plot_mapping.py draws both side by side
  (recordings/slam_replays/odom_vs_slam.png). Same four runs: odometry-only maps are fuller (all
  ~420-610 scans) and keep box faces straight and walls consistent between runs 8 and 9 (same
  scene); the SLAM maps rotate the box face (runs 7, 8, 9). Run 7 obstacle front (corridor
  |y| <= 0.2 m): odometry-only 1.68 m, SLAM 1.53 m, tape 1.69 m.

### 2026-11-18 — Loop test tooling (step 3), not run yet
- `drive_teleop` (hold-to-drive keyboard teleop for base_watchdog: /radar/cmd_vel_safe + /radar/enable
  at 20 Hz only while a key repeats within --hold 0.6 s; W/A/D/Q/E/arrows, Space stop; no reversing;
  refuses beside another commander or with the base actuated and unpowered; shows odometry and the
  distance to the start) and `launch/loop.launch.py` (base.launch.py + obstacles.launch.py with
  classical, depth_scan, both viewers, grid in odom; bag of 26 topics incl. /base/native_imu and
  wheel joints for offline odometry variants, and raw_frames for re-processing the depth).
- Checks: tests/test_teleop.py (4; suite 83/83). Teleop against a stand-in base in domain 77 over a
  pty: holding W gave 0.05 m/s commands with enable true (~18 Hz), D -0.2 rad/s, Space stop, zero and
  enable false after release; refused with battery 0.05 V + actuate, and beside a second
  /radar/enable publisher. loop.launch.py loads (not run: needs the robot powered and the radar free).
- README: the "## New model versions" heading had been dropped by the SLAM-section edit; restored.

### 2026-11-18 — Loop drive 16:16 (step 3): first real mapping baseline
- Operator drove `loop.launch.py actuate:=true` + `drive_teleop`: turn right 90 deg, then a ~1.5 m square
  with right turns, back to the start ("driving was terrible"; ended within centimetres of the start;
  a dragged cable made the wheels skid). recordings/2026-11-18_161643_loop: 368 s, 1602 depth scans,
  20 Hz odometry/IMU/wheel joints, 1604 raw frames (1.6 GB). The operator did not stop the launch; I
  stopped the teleop and then the launch with SIGINT after the drive (bag closed, metadata written).
- Odometry: wheel heading -497 deg vs IMU gyro -342 deg over the run; the two clean 90-deg turns agree
  within 2 deg, the ~155 deg excess is in short turns at 147-220 s (wheels counted 2-3x the rotation).
  End-to-start gap: wheel odometry 3.53 m; wheel distance + IMU heading 0.21 m (IMU: ends +18 deg).
  tests/tuning/imu_odometry_bag.py makes <run>/bag_imu with that odometry; slam_replay.sh names
  <run>/bag and <run>/bag_imu outputs <run> and <run>_imu.
- Maps (analysis/maps.png, analysis/odometry_vs_imu.png), end-to-start gap of each path:
  | odometry | odometry-only map | SLAM (slam_toolbox as is) |
  | wheel (recorded) | 3.53 m, walls doubled and bent | 1.63 m (82 scans matched) |
  | wheel + IMU | 0.21 m, one closed outline | 1.40 m, heading 89 deg off its odometry |
  SLAM partly repairs grossly wrong odometry but degrades good odometry, as on the short runs.
- Next: odom_use_imu:=true for drives (and no cable drag); radar SLAM improvements judged on this
  recording against the IMU odometry-only baseline (0.21 m over ~7 m).

### 2026-11-21 — Second loop drive recorded; faster driving
- recordings/2026-11-21_114608_loop (odom_use_imu:=true, 0.05 m/s caps): 469 s, 2063 depth scans,
  ~171 s of teleop, 2066 raw frames (2.1 GB). The operator's Ctrl+C reached the teleop only; I
  stopped the launch with SIGINT (bag closed). Not evaluated yet.
- Speed: loop.launch.py sets base_watchdog's max_speed / max_turn for its base only (GroupAction +
  SetParameter around base.launch.py; default 0.10 m/s, 0.35 rad/s = the watchdog's absolute caps,
  checked in the launch). drive_teleop now reads the caps from /base_watchdog/get_parameters and
  drives at them unless --speed/--turn are given. Checked dry in domain 77: params 0.1 / 0.35, the
  teleop announces 0.10 m/s, 20 deg/s. Suite 83/83.- 0.15 m/s on operator request: radar_navigation base_safety's absolute forward cap raised 0.10 -> 0.15
  (its defaults unchanged; its PROGRESS notes it); loop.launch.py max_speed default 0.15; drive_teleop
  accepts up to 0.15.

### 2026-11-21 — Loop drive 12:03 at 0.15 m/s with IMU odometry live
- recordings/2026-11-21_120341_loop: loop.launch.py actuate:=true odom_use_imu:=true (0.15 m/s,
  0.35 rad/s caps), 96 s, 409 depth scans, 7.2 m driven; commands never above 0.15 m/s / 0.35 rad/s,
  odometry speed over 0.5 s at most 0.157 m/s. Launch and bag stopped cleanly by the operator.
- Odometry: IMU heading -453.7 deg (initial right turn + square), wheels alone -476.8 deg; end-to-start
  gap: recorded (IMU) odometry 0.02 m, wheels-only rebuild 0.31 m.
- Maps (analysis/maps.png; plot_mapping.py now lays a single run side by side and treats every
  *_loop run as a loop): odometry-only path ends 0.02 m from its start, one consistent outline of the
  room (walls ~2 m either side, open to ~9 m behind the start); SLAM ends 1.83 m and 76 deg off its
  odometry, room outline shrunk and rotated. Same ranking as the 2026-11-18 loop.

### 2026-11-21 — Loop drive 12:48 (IMU odometry live, 0.15 m/s): clean rectangle
- recordings/2026-11-21_124819_loop: 123 s, 518 depth scans, 10.2 m driven (a ~3.4 x 1.75 m rectangle,
  right turns); commands within 0.15 m/s / 0.35 rad/s; wheels and IMU agree (357 vs 353 deg turned,
  end gaps 0.21 vs 0.19 m: no skidding). New tests/tuning/map_loop.sh [RUN]: both replays + figure.
- Odometry-only map: one closed, square outline of the room (~5.5 x 4.3 m) around the rectangle,
  opening to the far side; path ends 0.19 m from its start. SLAM: 151 scans matched, ends 3.37 m from
  its start and 123 deg off its odometry; outline bent. analysis/maps.png.- Ground truth (operator): the robot ended right on the start mark. So the odometry-only path's 0.19 m
  end gap is odometry drift over 10.2 m (~2 %), and SLAM's 3.37 m is error. Recording sessions done
  for now; three loops recorded (2026-11-18 16:16, 2026-11-21 12:03, 12:48; 11:46 not mapped).

### 2026-11-21 — Loop drive 12:57: room + corridor, 25.7 m
- recordings/2026-11-21_125734_loop: 286 s, 1248 depth scans, 25.7 m driven (IMU odometry live,
  commands within 0.15 m/s / 0.35 rad/s): out of the room through the opening on its far side, ~4.5 m
  along the corridor beyond, back, and round to the start. Turned -346 deg net (1149 deg in all).
- Odometry-only map (analysis/maps.png): the room (same outline as 12:48) and a straight ~2.4 m wide
  corridor about 12 m long, walls consistent on the way out and back. Path ends 1.12 m from its start
  (+0.17, +1.11 m, heading +14 deg); wheels-only rebuild 1.67 m. Ground truth not yet reported.
- SLAM: 384 scans matched; its path ends 0.96 m from its start, but its trajectory is wrong (never
  reaches the corridor's far end; ends 2.07 m from the odometry) and the map is bent: the end gap
  alone can flatter a wrong trajectory, so compare paths and maps, not just the end point.- 0.20 m/s on operator request: radar_navigation's absolute forward cap 0.15 -> 0.20 (its test's
  invalid example 0.2 -> 0.25); loop.launch.py max_speed default 0.20; drive_teleop accepts up to 0.20.

### 2026-11-21 — Loop drive 13:27 at 0.20 m/s: room + corridor
- recordings/2026-11-21_132752_loop: 190 s, 823 depth scans, 25.2 m driven at up to 0.20 m/s (commands
  capped at 0.200 m/s / 0.350 rad/s; measured 0.208 m/s over 0.5 s). Depth ~4 Hz, latency ~0.3 s; one
  1-s hiccup (1 Hz, latency 1.0 s) at 126 s.
- Odometry: IMU heading -2 deg net, wheels alone +29 deg (more wheel slip at this speed); end-to-start
  gap 0.54 m with IMU odometry, 2.39 m wheels-only.
- Odometry-only map: room and corridor again clean and consistent (corridor walls straight, seen out to
  ~15 m one way and ~3 m the other); path ends 0.54 m from its start. SLAM: 263 scans matched, ends
  3.62 m from its start and 66 deg off its odometry; the corridor comes out as two diagonal arms.- Map animation for a picture-in-picture over the operator's handheld video of this drive:
  tests/tuning/map_animation.py (own incremental grid with slam_toolbox's rules: 5 cm, a cell known
  above 2 passes, occupied above 10 % hits, no-obstacle beams skipped, 8.1 m range; scans in order of
  arrival, poses from /odom at capture). Final map vs the odometry-only replay: 95.2 % / 95.7 % of
  occupied cells within one cell (4286 vs 4369 cells). Output analysis/map_animation.mp4 (H.264 via
  OpenCV's FFmpeg backend; no ffmpeg CLI on the Jetson) + map_animation_sync.json.
