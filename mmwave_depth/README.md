# mmWave depth: trained models and the ROS package that uses them

Everything based on the trained mmWave depth model (raw radar I/Q → depth map), kept apart
from the radar-only stack in `~/radar_integration_ws`.

| Folder | What it is |
| --- | --- |
| `radar0_default_18h_32835901_step264329/` | Model bundle: the model, its radar profile and its own scripts (`mmwave_depth.py`, `live_depth.py`, browser viewer). See its README. |
| `radar_depth_navigation/` | ROS 2 package: `radar_depth` (depth maps), `depth_obstacles` (floor-filtered obstacles for the occupancy grid) and `depth_approach` (slow straight approach that stops before an obstacle), with their launch files. See its README. |
| `recordings/` | ROS bags recorded on the robot, for replaying the filters without the radar |
| `build/`, `install/`, `log/` | Build output of this folder's ROS workspace |

**New model versions:** put each exported bundle in its own folder here, next to the current
one. How to check and select it: `radar_depth_navigation/README.md`, "New model versions".

**Run** (this one `source` also sets up `~/radar_integration_ws`):

```bash
source ~/mmwave_depth/install/setup.bash
ros2 launch radar_depth_navigation depth.launch.py viewer:=true       # depth maps (step 1)
# or, instead (it includes the first; both own the radar, so never run them together):
ros2 launch radar_depth_navigation obstacles.launch.py viewer:=true   # + obstacles, occupancy (step 2)
# or: the approach-and-stop run (goal 1), with radar_navigation's guarded base; dry unless actuate:=true
ros2 launch radar_depth_navigation approach.launch.py viewer:=true
ros2 run radar_depth_navigation approach_go                           # second terminal: holds the enable
```

Floor runs (`actuate:=true`) are supervised only; follow the procedure in
`radar_depth_navigation/README.md`, "Approach and stop".

The Python environments stay where they were: `~/mmwave_env` for the bundle's own scripts,
`~/mmwave_ros_env` for the ROS node.
