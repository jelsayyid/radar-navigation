#!/bin/bash
# Mapping replay: a recorded run through depth_scan and slam_toolbox in its own ROS domain with the
# bag's clock. Writes the map, both trajectories and a summary. Nothing reaches the robot.
#
# Usage: slam_replay.sh BAG [VARIANT=slam] [RATE=2] [DOMAIN=77]
#   VARIANT slam: config/slam_toolbox_depth.yaml (scan matching + loop closing, the SLAM baseline)
#           odom: config/slam_toolbox_depth_odom.yaml (odometry-only mapping: scans at odometry poses)
#   BAG needs /radar/depth/points, /tf, /tf_static (odom -> base_footprint -> radar_link).
# Output: ~/mmwave_depth/recordings/slam_replays/<bag name>/<variant>/
#   summary.json, trajectory.csv, map.png, map.npy, map_info.json, *.log
set -u
BAG=$(realpath "$1"); VARIANT=${2:-slam}; RATE=${3:-2}; DOMAIN=${4:-77}
case $VARIANT in
  slam) PARAMS=slam_toolbox_depth.yaml ;;
  odom) PARAMS=slam_toolbox_depth_odom.yaml ;;
  *) echo "unknown variant $VARIANT (slam or odom)"; exit 2 ;;
esac
NAME=$(basename "$BAG")
case $NAME in                        # loop.launch.py runs: <run>/bag and the IMU copy <run>/bag_imu
  bag) NAME=$(basename "$(dirname "$BAG")") ;;
  bag_imu) NAME=$(basename "$(dirname "$BAG")")_imu ;;
esac
OUT=$HOME/mmwave_depth/recordings/slam_replays/$NAME/$VARIANT; mkdir -p "$OUT"
HERE=$(dirname "$(realpath "$0")")
set +u; source /opt/ros/humble/setup.bash; source ~/mmwave_depth/install/setup.bash; set -u
export ROS_DOMAIN_ID=$DOMAIN
set -m          # background jobs keep SIGINT, so cleanup can stop them
LIB=~/mmwave_depth/install/radar_depth_navigation/lib/radar_depth_navigation

$LIB/depth_scan --ros-args -p use_sim_time:=true > "$OUT/depth_scan.log" 2>&1 &
scan=$!
ros2 launch radar_depth_navigation slam.launch.py use_sim_time:=true \
  params:=$HOME/mmwave_depth/install/radar_depth_navigation/share/radar_depth_navigation/config/$PARAMS > "$OUT/slam_toolbox.log" 2>&1 &
slam=$!
/usr/bin/python3 "$HERE/slam_record.py" "$OUT" > "$OUT/record.log" 2>&1 &
rec=$!
sleep 5
ros2 bag play "$BAG" --clock --rate "$RATE" --topics /radar/depth/points /tf /tf_static > "$OUT/play.log" 2>&1
sleep 4                                              # let slam_toolbox finish the last scans and map
kill -INT $rec; wait $rec
kill -INT $slam $scan; wait $slam $scan 2>/dev/null
cat "$OUT/record.log" | grep -v "^\[" ; echo "slam_toolbox log:"; grep -vE "^\[INFO\] \[launch\]|process started|finished cleanly" "$OUT/slam_toolbox.log" | sed -E "s/\[[0-9]+\.[0-9]+\] //" | cut -c1-200 | sort | uniq -c | sort -rn | head -12
