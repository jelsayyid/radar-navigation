# Radar-guided TurtleBot3 navigation

**Team handoff:** [Complete recovered project guide](docs/PROJECT_HANDOFF.md) — learned-depth navigation, classical IQ baseline, deployment, results and limitations.


The canonical working project for Yale ECE 9500: TI AWR1843BOOST radar on a
Jetson Orin Nano / TurtleBot3 Waffle Pi, ROS 2 Humble. Real USB acquisition,
processed point clouds, occupancy marking and obstacle-evidence expiry have
been verified while stationary. Real wheel odometry and bounded supported-wheel
stop tests now pass. Radar-facing forward and left-turn directions are visually
verified with consistent commands, wheel odometry and TF. Floor motion remains
unauthorized and unvalidated.

```text
XDS110 USB -> awr1843_driver -> /radar/points -> radar_pipeline
                                |                 |-- processed points
                                |                 |-- aging occupancy + health
                                +-> optional browser viewer (ROS subscriber)
radar_tf: base_footprint -> radar_link (one publisher)
```

Everything required for the stationary system is in this repository and one
installable ROS package, `radar_navigation`. Wenqian's physically verified driver
and ROS viewer are integrated with their original history and attribution;
no separate hardware-driver repository/overlay is required.

## Build

On Ubuntu 22.04 / ROS 2 Humble:

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/radar_integration_ws/src
cd ~/radar_integration_ws/src
git clone https://github.com/jelsayyid/radar-navigation.git radar_navigation
cd ..
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build --symlink-install --packages-select radar_navigation
```

The lab Jetson already uses this workspace. Check XDS110 power/USB enumeration
and `dialout` membership before operating. OpenCR is not a radar interface.

## Start and stop

From a fresh Jetson terminal:

```bash
~/radar_integration_ws/src/radar_navigation/scripts/start_stationary.sh viewer:=true
```

Or, after `source ~/radar_integration_ws/install/setup.bash`:

```bash
ros2 launch radar_navigation system.launch.py viewer:=true
```

**Ctrl+C in the launch terminal stops the system and sends `sensorStop`.** Omit
`viewer:=true` for headless acquisition/mapping. The launch starts no motor or
control nodes. Do not run an old driver/viewer serial session alongside it.

The current top-plate mount defaults to **(0.150, 0.060, 0.190) m**, nominal zero
rotation, from `base_footprint` to `radar_link`. No mount override or separate TF
command is needed. The ruler survey is accurate only to approximately 1-2 cm;
angles were visually estimated. Secure and recheck the mount before movement.

## Raw radar through the DCA1000

With the DCA1000EVM attached, the radar's raw I/Q can be streamed instead of its on-chip
point cloud:

```bash
ros2 launch radar_navigation dca.launch.py
```

This publishes every raw frame (`/radar/raw_iq`) and range/Doppler/azimuth spectra with a
bird's-eye heatmap (`/radar/heatmap`, `/radar/heatmap_grid`) at 10 Hz. It owns the radar's
command port, so do not run it alongside the stationary launch. Setup, topics and what is not
yet verified: [DCA1000 streaming](docs/DCA1000_STREAMING.md).

## Real base odometry and radar control

```bash
~/radar_integration_ws/src/radar_navigation/scripts/start_drive.sh
```

Starts guarded OpenCR bring-up, real odom, radar mapping in `odom`, and reactive
**dry output**. Ctrl+C stops the composition. Motor actuation defaults off; no
enable lease is generated. Do not run this alongside the stationary launch.
See [base operation and safety interfaces](docs/BASE_INTEGRATION.md) and
[corrected supported-wheel results](docs/BASE_ALIGNMENT_TEST_2026-11-08.md) before any powered
test. Floor movement requires explicit approval and supervision.

## View and inspect

Forward port 8765 through SSH and open `http://localhost:8765` for source points.
For the processed occupancy map in a graphical ROS session:

```bash
rviz2 -d "$(ros2 pkg prefix radar_navigation)/share/radar_navigation/config/stationary.rviz"
ros2 topic hz /radar/points
ros2 topic hz /radar_front/points
ros2 topic echo /radar_front/status
```

Source/processed clouds run near 10 Hz; occupancy near 5 Hz. Source fields are
x/y/z/velocity/snr/noise; processed fields are x/y/z/doppler, with quality retained
in metadata. Default mapping frame `base_footprint` is **stationary only**. Moving
mapping uses real measurement-time odometry in the drive launch. The
[measured native/canonical adapter](docs/BASE_COORDINATES.md) makes radar-facing
+x forward without changing the surveyed radar mount or native firmware.

## Layout and evidence

| Path | Purpose |
| --- | --- |
| `radar_navigation/driver/` | Integrated Wenqian hardware driver and packet framing |
| `radar_navigation/dca/` | DCA1000 raw I/Q streaming driver and NumPy range/Doppler/azimuth processing |
| `launch/dca.launch.py` | Raw radar streaming: radar mount TF and `dca1000_driver` only |
| `radar_navigation/` | Cloud conversion, filtering, occupancy, replay and control research |
| `launch/system.launch.py` | Stationary sensing; one radar TF and serial owner |
| `launch/drive.launch.py`, `base.launch.py` | Real base/odom, guarded commands and odom-frame radar composition |
| `config/` | Installed default mount, radar profile, RViz and experimental Nav2 settings |
| `radar_viewer.py` | Subscriber-only browser viewer by default |
| `dca1000_capture/` | Standalone raw ADC (IQ) capture through a DCA1000EVM; not part of the ROS package |
| `tests/`, `tests_ros/` | Offline and isolated-domain middleware/PTY tests |
| `scripts/`, `docs/`, `results/` | Analysis, operation and compact experiment evidence |

November 8 physical experiment: no target-region returns in clean absent phases;
two persistent groups with the assembly present; cells stayed occupied with
support boxes retained. After all added objects were removed, two cells became
unknown 1.529/1.639 s after last fresh evidence while acquisition continued.
Mixed reflector/marker/support returns do not establish isolated foil accuracy.
Raw bags are preserved outside Git at `~/radar_integration_artifacts/`.

[Operation, recording, analysis and development](docs/STATIONARY_SYSTEM.md) ·
[Physical measurements and plots](docs/TOP_PLATE_EXPERIMENT_2026-11-08.md) ·
[Engineering journal](PROGRESS.md) · [Contribution history](CONTRIBUTORS.md)

No physical autonomous floor navigation or stopping-distance validation is claimed.
Next: explicitly approved, supervised low-speed radar stop test on the floor,
followed by measured avoidance and odometry drift trials. Supported-wheel stops
measured 0.213 s explicit zero, 0.209 s disable, 0.435 s command-source death and
0.575 s watchdog/base death. These are not floor stopping distances.

The broader Jetson middleware suite exposes an [optional native Nav2 teardown
failure](docs/NAV2_NATIVE_TEARDOWN.md); the stationary system does not run Nav2.
[Consolidation validation](results/consolidation_20261108/validation.json) records
29 offline passes, five middleware passes/one optional failure, install checks
and the subsequent real stationary smoke.
