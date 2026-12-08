#!/usr/bin/env bash
# One supervised approach-and-stop run on the floor, both radar sources live and recorded.
#
#   run_stop_compare.sh classical|depth STOP_GAP MAX_TRAVEL [DELAY_S]
#
#   classical|depth: what depth_approach stops on (approach.launch.py stop_source); the other source
#       runs and is recorded too (classical:=true): learned depth -> /radar_front grid, classical
#       point cloud -> /radar_classical grid, both from the same raw frames.
#   STOP_GAP: m from the robot's front to the source's nearest corridor point at the stop, or auto
#       (depth 0.75 calibrated, classical 0.60). A corner reflector's classical point is its inner
#       corner, ~0.18 m behind the front edges a tape measures to (run 9, 2026-11-17).
#   MAX_TRAVEL: m, the odometry backstop: at most the clear floor ahead minus a safe gap.
#   DELAY_S (default 90): the drive starts DELAY_S s after the stack is up; the script prints the
#       wall-clock start time first ("THE ROBOT DRIVES ... AT"). Operator at the power switch.
#
# Writes ~/mmwave_depth/recordings/<date>_stop_<source>_<time>/: launch.log, bag/, raw_frames/
# (the frames the model used, with odometry speed), go.log (approach_go), run.json (the run's
# record from approach_runs.jsonl). Stops everything it started on exit or Ctrl+C.
set -u
# Job control: without it, bash starts background jobs with SIGINT ignored, and then neither
# ros2 launch nor its nodes stop on the INT that cleanup sends (2026-11-17).
set -m
src=${1:?classical or depth}; gap=${2:?stop gap m or auto}; travel=${3:?max travel m}; delay=${4:-90}
case "$src" in classical|depth) ;; *) echo "source must be classical or depth" >&2; exit 1;; esac
out="$HOME/mmwave_depth/recordings/$(date +%F)_stop_${src}_$(date +%H%M%S)"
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
    pids=()
}
trap cleanup EXIT INT TERM
if fuser /dev/ttyACM0 /dev/ttyACM1 /dev/ttyACM2 >/dev/null 2>&1; then
    echo "a radar or OpenCR port is in use: stop the other launch first" >&2; exit 1
fi
ros2 launch radar_depth_navigation approach.launch.py actuate:=true stop_source:="$src" classical:=true \
    stop_gap:="$gap" max_travel:="$travel" record_raw:="$out/raw_frames" > "$out/launch.log" 2>&1 &
pids+=($!)
echo "waiting for the stack ..."
ready=0
for _ in $(seq 1 30); do
    sleep 3
    s=$(timeout 3 ros2 topic echo --once --full-length /radar/depth/approach_status std_msgs/msg/String 2>/dev/null)
    if echo "$s" | grep -q 'waiting_for_enable'; then ready=1; break; fi
done
if [ $ready = 0 ]; then echo "depth_approach not ready after 90 s; see $out/launch.log" >&2; exit 1; fi
grep -m1 "approach: base" "$out/launch.log"
ros2 bag record -o "$out/bag" /radar/depth/points /radar/depth/obstacles /radar/depth/status \
    /radar/classical/points /radar/classical/obstacles /radar_front/points /radar_front/occupancy \
    /radar_classical/points /radar_classical/occupancy /radar/depth/approach_status /radar/cmd_vel_safe \
    /radar/enable /odom /tf /tf_static /base/watchdog_status /base/driver_cmd_vel > "$out/bag.log" 2>&1 &
pids=("$!" "${pids[@]}")
sleep 3
start=$(python3 -c "import time; print(int(time.time()) + $delay)")
echo "THE ROBOT DRIVES (stop on $src, stop gap $gap, at most $travel m) AT $(date -d @"$start" +%H:%M:%S)"
ros2 run radar_depth_navigation approach_go --start-at "$start" < /dev/null 2>&1 | tee "$out/go.log"
sleep 3
cleanup
tail -n 1 "$HOME/mmwave_depth/recordings/approach_runs.jsonl" > "$out/run.json"
echo "recorded in $out"
