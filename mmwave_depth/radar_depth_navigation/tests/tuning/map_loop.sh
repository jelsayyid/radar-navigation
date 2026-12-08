#!/bin/bash
# Maps for one loop.launch.py recording: odometry-only and SLAM replays, then the side-by-side figure.
#
# Usage: map_loop.sh [RUN_DIR]     (default: the newest ~/mmwave_depth/recordings/*_loop)
# Needs the run to be finished (bag/metadata.yaml). Writes RUN_DIR/analysis/maps.png and prints how far
# each path ends from its start. Replays run in ROS domain 77 (slam_replay.sh): nothing reaches the robot.
set -u
RUN=${1:-$(ls -dt ~/mmwave_depth/recordings/*_loop 2>/dev/null | head -1)}
RUN=$(realpath "$RUN")
HERE=$(dirname "$(realpath "$0")")
if [ ! -f "$RUN/bag/metadata.yaml" ]; then
  echo "$RUN/bag is not closed (no metadata.yaml): stop loop.launch.py (Ctrl+C) and wait for it to exit" >&2
  exit 1
fi
if pgrep -f "ros2 bag record -o $RUN/bag" > /dev/null; then
  echo "still recording into $RUN/bag: stop loop.launch.py first" >&2
  exit 1
fi
NAME=$(basename "$RUN")
echo "run $NAME: replaying (odometry-only, then SLAM; about 2 x the drive's length / 2)"
for v in odom slam; do
  "$HERE/slam_replay.sh" "$RUN/bag" $v 2 > /dev/null 2>&1 || echo "$v replay failed: see ~/mmwave_depth/recordings/slam_replays/$NAME/$v/" >&2
done
mkdir -p "$RUN/analysis"
set +u; source /opt/ros/humble/setup.bash; set -u
/usr/bin/python3 "$HERE/plot_mapping.py" "$RUN/analysis/maps.png" "$NAME" 2>&1 | grep -E "path ends|saved"
