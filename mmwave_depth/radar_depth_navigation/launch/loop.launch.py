"""Loop test: drive the robot by hand (drive_teleop) while the radar pipeline runs, and record it all.

Starts, for one recorded drive:
- radar_navigation's base.launch.py, unmodified: the guarded OpenCR base and wheel odometry
  (actuate:=true lets drive_teleop move it; odom_use_imu passes through, default false as there).
  Its watchdog's speed caps are set for this launch only (max_speed, max_turn; default 0.20 m/s and
  0.35 rad/s, the watchdog's absolute limits; base.launch.py alone keeps 0.05 and 0.2);
- obstacles.launch.py: radar_depth (learned depth, raw frames saved for re-processing), depth_obstacles,
  radar_node as /radar_front in odom, the classical point cloud, depth_scan, and both viewers
  (depth viewer :8765, scan viewer :8766);
- ros2 bag record of everything the mapping replays need: depth points, scans, obstacles, the
  classical cloud, odometry, wheel joints, IMU, TF, base status and commands.
No controller: drive_teleop, in a second terminal, is the only thing that commands the base.

Output: ~/mmwave_depth/recordings/<date>_<time>_<name>/ with bag/, raw_frames/ and run.json.
Then: tests/tuning/slam_replay.sh <that folder>/bag odom|slam, and the loop evaluation.
"""
import json
import os
import time
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter

ABSOLUTE_CAPS = (0.20, 0.35)       # radar_navigation base_safety.BaseLease: m/s, rad/s (0.10 m/s until 2026-11-21)

TOPICS = [
    '/tf', '/tf_static', '/odom', '/joint_states', '/base/native_joint_states', '/base/native_imu',
    '/sensor_state', '/base/watchdog_status', '/base/driver_cmd_vel', '/radar/cmd_vel_safe', '/radar/enable',
    '/radar/depth/image', '/radar/depth/info', '/radar/depth/points', '/radar/depth/status',
    '/radar/depth/obstacles', '/radar/depth/obstacle_labels', '/radar/depth/obstacle_status',
    '/radar/depth/scan', '/radar/depth/scan_status', '/radar_front/points', '/radar_front/occupancy',
    '/radar/classical/points', '/radar/classical/obstacles', '/radar_classical/points', '/radar_classical/occupancy']


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    out = Path(os.path.expanduser(arg('root'))) / f'{time.strftime("%Y-%m-%d_%H%M%S")}_{arg("name")}'
    out.mkdir(parents=True, exist_ok=False)
    actuate = arg('actuate').lower() == 'true'
    max_speed, max_turn = float(arg('max_speed')), float(arg('max_turn'))
    if not (0 < max_speed <= ABSOLUTE_CAPS[0] and 0 < max_turn <= ABSOLUTE_CAPS[1]):
        raise ValueError(f'max_speed must be in (0, {ABSOLUTE_CAPS[0]}] m/s and max_turn in (0, {ABSOLUTE_CAPS[1]}] rad/s '
                         '(the base watchdog refuses more)')
    record = arg('record').lower() == 'true'
    (out / 'run.json').write_text(json.dumps(dict(
        started=time.strftime('%Y-%m-%d %H:%M:%S'), actuate=actuate, odom_use_imu=arg('odom_use_imu'),
        max_speed=max_speed, max_turn=max_turn,
        record=record, topics=TOPICS if record else [], note=arg('note')), indent=1))
    robot = Path(get_package_share_directory('radar_navigation')) / 'launch'
    here = Path(get_package_share_directory('radar_depth_navigation')) / 'launch'
    actions = [
        # the caps reach base_watchdog as parameters; the group keeps them to the base's nodes
        GroupAction([SetParameter('max_speed', max_speed), SetParameter('max_turn', max_turn),
                     IncludeLaunchDescription(PythonLaunchDescriptionSource(str(robot / 'base.launch.py')),
                                              launch_arguments={'actuate': arg('actuate'),
                                                                'odom_use_imu': arg('odom_use_imu')}.items())]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(here / 'obstacles.launch.py')),
                                 launch_arguments={'fixed_frame': 'odom', 'classical': 'true', 'viewer': 'true',
                                                   'scan_viewer': 'true',
                                                   'record_raw': str(out / 'raw_frames') if record else ''}.items())]
    if record:
        actions.append(ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', str(out / 'bag'), *TOPICS],
                                      output='log', name='bag_record'))
    actions.append(LogInfo(msg=f'loop test: base {"ACTUATED" if actuate else "dry (actuate:=false)"}, '
                               f'up to {max_speed:.2f} m/s and {max_turn:.2f} rad/s; '
                               f'recording {"to " + str(out) if record else "OFF"}; drive with: '
                               'ros2 run radar_depth_navigation drive_teleop   (in a second terminal)'))
    return actions


def generate_launch_description():
    defaults = dict(
        actuate='false',        # true: drive_teleop can move the robot (base_watchdog's actuate)
        odom_use_imu='false',   # base.launch.py's; the bag keeps IMU and wheel joints for both versions offline
        max_speed='0.20',       # m/s, base watchdog cap for this launch (its absolute limit; base.launch.py: 0.05)
        max_turn='0.35',        # rad/s, likewise (absolute limit; base.launch.py: 0.2)
        name='loop',            # folder suffix
        root='~/mmwave_depth/recordings',
        record='true',          # false: run without recording (try the teleop)
        note='')                # free text for run.json, e.g. the tape measurements
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
        OpaqueFunction(function=setup)])
