# TurtleBot3 radar-only navigation: project handoff

This repository consolidates the integration workspace and source recovered from the Jetson on 2026-12-07. It preserves the existing main branch's standalone raw capture code and the Jetson's uncommitted DCA1000/base updates. The source was recovered from multiple independent workspaces; it is not a newly validated monolithic build.

## Start here

- [Mapping pipeline specification](../mmwave_depth/radar_depth_navigation/docs/MAPPING_PIPELINE.md): full model input, signal processing, coordinate frames, filters, odometry, mapping algorithm, timing and limitations.
- [Learned navigation package](../mmwave_depth/radar_depth_navigation/README.md) and [engineering journal](../mmwave_depth/radar_depth_navigation/PROGRESS.md): deployment, launch options, approach/stop, avoidance, scans, replay and tests.
- [Raw IQ baseline](../radar-iq/README.md) and [streaming details](../radar-iq/docs/STREAMING.md): capture, FFT processing, CFAR and ROS interface.
- [Model export bundle](../mmwave_depth/radar0_default_18h_32835901_step264329/README.md) and [model metadata](../mmwave_depth/radar0_default_18h_32835901_step264329/model.json): inference preprocessing, postprocessing, and original training revision.
- [Base integration](BASE_INTEGRATION.md), [base coordinates](BASE_COORDINATES.md), [DCA1000 streaming](DCA1000_STREAMING.md), and [integration journal](../PROGRESS.md): earlier integration and physical validation.

## System and variants

The deployed learned pipeline uses AWR1843BOOST + DCA1000, raw I/Q, FFT-based spectrum preprocessing, ONNX occupancy inference, first occupied range-bin depth, 3D point projection, obstacle filtering, planar scan, wheel/IMU odometry and occupancy-grid insertion. The final documented odometry-only maps are **not SLAM**; the scan-matching SLAM variant was evaluated separately and performed worse on the reported runs. See the mapping specification for exact values and limitations.

The root ROS package (`radar_navigation`) includes earlier on-chip point-cloud integration, guarded control, and a raw IQ streaming path; `dca1000_capture/` is the standalone capture utility. `radar-iq/` is a separate classical raw IQ implementation. Do not assume these implementations all run simultaneously; they may compete for the radar command port. `archive/legacy/` is historical source, not a current deployment target. The Jetson's differing standalone raw profile is retained as `results/recovered_dca1000/jetson_awr1843_raw.cfg` rather than replacing the existing main-branch profile.

## Deployment layout

The source paths below are historical workspace conventions, not credentials. Install on a suitable ROS 2 Humble / Jetson system following the linked package READMEs. Do not run a blanket colcon build over this entire repository; the base, raw-IQ and learned-depth workspaces have separate build and environment requirements. Build the root package in `~/radar_integration_ws/src/radar_navigation`, the raw IQ packages in a separate `~/radar_iq_ws/src/radar-iq`, and copy the `mmwave_depth/` subtree to `~/mmwave_depth` (or adapt paths/launch arguments). To build only the root package, use `colcon build --base-paths src/radar_navigation --packages-select radar_navigation` in the base workspace; keep separate package subtrees outside that base workspace or use explicit discovery as needed. Source the base overlay before building depth. The captured pip inventories in `environment/` are reference snapshots, not portable lockfiles; ROS, JetPack, CUDA and ONNXRuntime must be compatible.

Keep actuation disabled until the documented preflight is satisfied. Do not launch two radar owners at once. Floor runs require operator supervision and a verified stop mechanism. See the learned navigation README for the dry-mode workflow and limits.

## Evidence and reproducibility

- `mmwave_depth/recordings/`: selected run metadata, trajectory CSVs, quantitative summaries and radar map figures. Original raw bags/frames are absent; existing replay commands need the separately held recordings.
- `results/recovered_hardware/`: selected older reports, numeric measurements and analysis scripts. Historical artifact paths are generalized; some data referenced by the scripts remains on the Jetson.
- `results/`: original compact validated integration artifacts, retained alongside recovered evidence.

The supplied ONNX transfer was truncated; it is deliberately not committed. The original file on the Jetson is `~/mmwave_depth/radar0_default_18h_32835901_step264329/model.onnx` (about 114 MiB). Expected SHA-256: `66f189080002d9d86e61788434b1c1146cf7a0c8fd904d00e73d3598dc3c5401`. Verify a fresh copy before use. The model bundle's `selftest.npz` is also absent. The original training source and dataset are not present; training metadata/configuration are retained, with machine-specific lab paths replaced. Obtain these artifacts from the team separately if needed and permitted.

## Publication and scope

The existing project and recovered packages are designated proprietary or have unspecified licensing. This handoff does not grant a license or permission to publish externally. Share with authorized teammates in a private repository unless the rights holders explicitly approve public release. No shell histories, account configs, SSH keys, assistant session metadata, virtual environments, raw bags, or incomplete weights are included. Machine-specific account paths and private compute paths were generalized. Existing published author attribution is retained. Prior Git history was not rewritten; existing public exposure is not undone by this handoff.
