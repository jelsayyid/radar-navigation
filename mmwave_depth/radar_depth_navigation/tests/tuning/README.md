# Motion-correction tuning tools (2026-11-16)

Offline tools used to tune the motion notch on raw frames recorded with `record_raw:=<dir>`.
Not collected by pytest. Run them in `~/mmwave_ros_env` (they use the bundle's model on CUDA).

| Script | What it does |
| --- | --- |
| `tune.py RAW_DIR START_GAP` | Global vs background-preserving ego-Doppler correction (sign, gain) and a first notch sweep |
| `tune2.py RAW_DIR START_GAP` | Notch cut-off / attenuation sweep: model bursts, corridor gap vs odometry, at-rest effect |
| `grid_replay.py RAW_DIR ODOM_JSON START_UNIX` | Rebuilds radar_node's occupancy grid offline (radar_navigation.core) per notch and confirmations; `COMBOS` env var picks the settings |
| `plot_occupancy.py`, `plot_tuning.py` | The figures in `recordings/2026-11-16_approach_run6_notch/` |
| `zone_eval.py RAW_DIR START_GAP ...` | Whether the ignored near zone (min_depth) can shrink: false near readings per zone |
| `compare_grids.py BAG LABEL` | Phantom cells in the free floor and nearest corridor cell vs odometry, at rest vs driving, from any bag with `/radar_front/occupancy` and `/odom` |
| `classical_cloud.py` | Offline emulation of the radar firmware's point cloud (windowed FFTs, CFAR range + Doppler, angle) on recorded raw frames |
| `compare_sources.py RAW_DIR BAG LABEL` | The grid from the learned depth vs from the emulated point cloud, on the same recorded motion |
| `plot_sources.py` | The figure in `recordings/2026-11-17_grid_comparison/` |
| `run_drive_compare.sh onchip\|depth CLEAR_AHEAD [DIST] [DELAY]` | Floor A/B: one supervised straight drive with the radar's own point cloud or the learned depth, recorded and scored. Needs the robot on the floor and the operator at the power switch |

`START_GAP` is the corridor gap depth_approach reported at rest just before the run; ODOM_JSON is
`[(t - start, x, y, yaw), ...]` extracted from the run's bag (`/odom`). Results: PROGRESS.md, 2026-11-16.
