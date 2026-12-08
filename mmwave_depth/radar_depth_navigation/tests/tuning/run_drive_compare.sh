#!/usr/bin/env bash
# One supervised straight drive with one radar source, recorded, then its occupancy grid scored.
# Run it twice from the same tape-measured spot (onchip, then depth) for an A/B on identical motion.
#
#   run_drive_compare.sh onchip|depth CLEAR_AHEAD_M [DISTANCE_M] [DELAY_S]
#
#   onchip: radar_navigation's drive.launch.py (controller:=false actuate:=true): the radar's own
#           point cloud (awr1843_driver, config/awr1843_profile.cfg) -> radar_node /radar_front.
#   depth:  radar_navigation's base.launch.py actuate:=true + this package's obstacles.launch.py
#           fixed_frame:=odom motion_notch_m:=1.04: the learned depth -> radar_node /radar_front.
#   CLEAR_AHEAD_M: tape-measured free floor ahead of the robot's front (the obstacle's distance);
#           the drive is at most min(1.0, CLEAR_AHEAD_M - 0.6) m (tests/direction_check.py).
#   DISTANCE_M (default 0.85) and DELAY_S (default 60): the drive starts DELAY_S s after the
#           stack is up; the script prints the wall-clock start time first. Power switch ready.
#
# Writes ~/mmwave_depth/recordings/<date>_<source>_drive_<time>/: bag, launch log, drive record,
# and grid.json (tests/tuning/compare_grids.py). Stops everything it started on exit or Ctrl+C.
set -u
# Job control: without it, bash starts background jobs with SIGINT ignored, and then neither
# ros2 launch nor its nodes stop on the INT that cleanup sends (2026-11-17).
set -m
source_kind=${1:?onchip or depth}; clear=${2:?clear-ahead metres}; distance=${3:-0.85}; delay=${4:-60}
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
out="$HOME/mmwave_depth/recordings/$(date +%F)_${source_kind}_drive_$(date +%H%M%S)"
mkdir -p "$out"
set +u; source "$HOME/mmwave_depth/install/setup.bash"; set -u   # colcon setup files read unset variables
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
pids=()
cleanup() {
    for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null; done
    for _ in $(seq 1 120); do      # up to 60 s: the radar halts and reboots, launch escalates
        alive=0; for p in "${pids[@]}"; do kill -0 "$p" 2>/dev/null && alive=1; done
        [ $alive = 0 ] && break; sleep 0.5
    done
    for p in "${pids[@]}"; do kill -0 "$p" 2>/dev/null && echo "WARNING: pid $p still running after SIGINT" >&2; done
}
trap cleanup EXIT INT TERM
if fuser /dev/ttyACM0 /dev/ttyACM1 /dev/ttyACM2 >/dev/null 2>&1; then
    echo "a radar or OpenCR port is in use: stop the other launch first" >&2; exit 1
fi
case "$source_kind" in
  onchip)
    ros2 launch radar_navigation drive.launch.py controller:=false actuate:=true > "$out/launch.log" 2>&1 &
    pids+=($!); radar_topics="/radar/points";;
  depth)
    ros2 launch radar_navigation base.launch.py actuate:=true > "$out/base.log" 2>&1 &
    pids+=($!)
    ros2 launch radar_depth_navigation obstacles.launch.py fixed_frame:=odom motion_notch_m:=1.04 \
        record_raw:="$out/raw_frames" > "$out/launch.log" 2>&1 &
    pids+=($!); radar_topics="/radar/depth/points /radar/depth/obstacles /radar/depth/status";;
  *) echo "source must be onchip or depth" >&2; exit 1;;
esac
echo "waiting for the stack ..."; sleep 30
if ! timeout 10 ros2 topic echo --once /radar_front/occupancy >/dev/null 2>&1; then
    echo "no occupancy grid after 30 s; see $out/*.log" >&2; exit 1
fi
ros2 bag record -o "$out/bag" $radar_topics /radar_front/points /radar_front/occupancy /radar_front/status \
    /odom /tf /tf_static /base/watchdog_status /radar/cmd_vel_safe /radar/enable > "$out/bag.log" 2>&1 &
pids=("$!" "${pids[@]}")
start=$(python3 -c "import time; print(int(time.time()) + $delay)")
echo "THE ROBOT DRIVES ${distance} m STRAIGHT AT $(date -d @"$start" +%H:%M:%S) (source: $source_kind)"
python3 "$here/../direction_check.py" --straight-confirmed --clear-ahead "$clear" --distance "$distance" \
    --timeout $(python3 -c "print(min($distance / 0.04 + 5, 30))") --start-at "$start" --output "$out/drive"
sleep 4
cleanup; pids=()
python3 "$here/compare_grids.py" "$out/bag" "$source_kind drive" --json "$out/grid.json"
echo "recorded in $out"
