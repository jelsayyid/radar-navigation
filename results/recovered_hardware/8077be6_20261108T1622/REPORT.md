# Jetson stationary integration report

Date: November 8, 2026. Host: ubuntu; architecture: aarch64; ROS 2 Humble.

Deployment and stationary real-radar data-path checks passed. Operator-assisted
surveyed reflector accuracy/signs and physical-removal validation remain blocked:
placement coordinates and removal confirmation were requested but not received.
No robot motion was commanded; no motor, navigation controller, or control nodes
were launched. All test processes were stopped and the bag was finalized.

## Revisions and preservation

- Separate overlay: ~/radar_integration_ws
- Navigation checkout: ~/radar_integration_ws/src/radar_navigation
- Exact navigation revision: 8077be6a5c1cbf996d914daf03203b3f5c6771ed (detached HEAD).
- Preserved driver checkout: ~/radar-bot-navigation
- Exact preserved revision: 9bee6926c19a846af50e3197726adbf625b8291b.
- Both checkouts clean at completion. Driver remains one commit ahead of its
  cached origin/main. No fetch, reset, rebuild, or source edits in that workspace.
- Driver configuration and installed mount files were read, not modified.
- Host XDS110 if00/if03 enumerated as ttyACM1/ttyACM2. OpenCR remained ttyACM0.
  Both radar ports were unowned before acquisition and after shutdown.

## Tests

- colcon build --symlink-install --packages-select radar_navigation: PASS.
- Offline unittest discovery: 26 tests PASS, 0 failures (1.655 s).
- Required test_cloud_input.py middleware suite, ROS_DOMAIN_ID=89:
  1 test PASS, 0 failures (5.936 s). Synthetic best-effort input, measured TF,
  occupancy, stale health and expiry were checked. Other tests_ros suites were
  not run. These results are separate from physical results below.
- Middleware log includes a transient 'Cloud rejected:' startup warning; all
  assertions passed. Physical cloud processing log contains no such warning.

## Real radar results (domain 30)

The preserved driver was the sole serial owner and radar_tf the sole static
mount publisher. cloud.launch.py had only the cloud-input perception node.
No /cmd_vel endpoints were discovered. No odometry/dynamic TF was available;
fixed_frame=base_footprint was used only for this stationary session.

Steady measurement window (approximately 63.6 s, excludes observer discovery):

| Output | Measured Hz |
| --- | ---: |
| /radar/points | 9.998697 |
| /radar_front/points_raw | 10.000128 |
| /radar_front/points | 10.000215 |
| /radar_front/occupancy | 5.000138 |

Required 30-second probe elapsed 30.018824 s; raw 278 messages
(9.260856 Hz), processed 277 (9.227543 Hz).
This full-window estimator includes subscription discovery; it differs from the
steady first-to-last message interval estimator. No hardware frame counter is
available, so frame gaps/resets remain null, not zero.

Host source timestamp to probe receipt: median 19.486467
ms, p95 21.271235 ms. This is not physical radar
acquisition latency. Bag source header intervals: median 99.9784 ms, p95
110.080724 ms, maximum 264.374897 ms; occasional arrival/timestamp jitter exists.

Observed source schema: FLOAT32 x/y/z/velocity/snr/noise at offsets
0/4/8/12/16/20, point_step=24, little endian, frame radar_link. Raw and processed
clouds carry FLOAT32 x/y/z/doppler, point_step=16. Raw frame is radar_link;
processed frame is base_footprint. Metadata retains source quality and explicitly
marks subscriber sequence, not a hardware frame number.

Live TF: base_footprint -> radar_link, translation (0.036,-0.065,0.185) m,
identity rotation; one publisher and one recorded static transform. Across
5382 matched raw points, conversion error was zero.
Across 6149 processed points, maximum distance from
a once-transformed source point was 2.51855421e-07
(position in m; velocity was unchanged). Matching includes the prior 0.51 s
because the filter retains 0.5 s history and deduplicates voxels. This validates
numeric transforms, not physical sign/accuracy against a surveyed target.
Metadata quality comparison: 10782 values,
maximum absolute difference 0.0.

Live occupancy: 200 x 200 cells, 0.1 m resolution, origin (-10,-10);
maximum 66 occupied cells during observation.
The probe's last map contained 12 occupied and
39988 unknown cells. These were unsurveyed environmental returns.

After SIGINT to only the acquisition launch started by this task:

- Stale status after last source receipt: 0.546613 s.
- All 40,000 cells unknown after last source receipt: 1.688433 s.
- Relative to source header time: 0.549284 s
  stale and 1.691101 s all unknown.
- These are actual input-cessation measurements, not physical target removal.
  Receipt-based measurements include observer dispatch delay.
- Driver logged 'radar stopped' and exited cleanly. Static TF reported exit -2
  from SIGINT; driver rosout emitted an invalid-context shutdown log warning.
  Cloud pipeline subsequently exited cleanly; recorder flushed and finalized.

## Recording and evidence

Artifact root: ~/radar_integration_artifacts/8077be6_20261108T1622

- stationary_bag/: finalized SQLite3 rosbag, 178.199196 s, 37.6 MiB,
  7,594 messages. Source 1,229; raw/processed/metadata 1,230 each; status 1,783;
  occupancy 891; tf_static 1. One-count subscriber differences do not establish
  hardware loss. /tf was requested but never published and has no bag messages.
- measured_results.json: detailed rates, schemas, transformations, timing and
  per-topic bag counts.
- probe_30s.json and probe_30s.log: required live probe output.
- observations.jsonl: timestamped passive cloud/metadata/map/health/TF evidence.
- live_graph.json: observed nodes, topic endpoint QoS and publisher counts.
- operator_events.jsonl: acquisition and remaining process stop timestamps.
- build.log, offline_tests.log, middleware_tests.log, driver.log, cloud.log,
  bag.log, bag_info.txt, deployment.log, final_inventory.txt, ros_logs/.
- stationary_observer.py and analyze_stationary.py: measurement/reanalysis code.
- commands.txt: command inventory; SHA256SUMS: artifact integrity hashes.

## Remaining work

Operator-assisted physical validation is incomplete. Obtain a target type and
surveyed x/y/z positions relative to base_footprint, record its returns and
occupied cells, then request target removal and measure cell expiry while
acquisition continues. Forward/left/up physical signs and surveyed position
error are unmeasured; no accuracy claim is made. Reuse the deployed overlay and
preserved serial driver for that session. Before any future moving-robot task,
provide valid measurement-time odometry and fixed_frame=odom; no static odom
transform was invented here.
