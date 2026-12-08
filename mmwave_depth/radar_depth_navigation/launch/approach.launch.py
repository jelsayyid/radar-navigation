"""Slow straight approach that stops before an obstacle, optionally then goes around it.

    ros2 launch radar_depth_navigation approach.launch.py                  # base dry: wheels never turn
    ros2 launch radar_depth_navigation approach.launch.py actuate:=true    # floor run, supervised only
    ros2 launch radar_depth_navigation approach.launch.py actuate:=true avoid:=true   # stop, turn, go past
    ros2 launch radar_depth_navigation approach.launch.py base:=false      # stationary: gap monitor only
    ros2 launch radar_depth_navigation approach.launch.py actuate:=true stop_source:=classical  # stop on the
                                                    # classical radar point cloud (both sources recorded)

Distances (stop_gap, start_gap, gaps in the status) are calibrated: obstacles are published
range_offset (0.15 m) further than the model reads them (tape, 2026-11-16). The stop must still
come while the obstacle is a full depth step (0.17 m) beyond the ignored near zone (min_depth, in
the model's own distances), so stop_gap cannot be less than 0.60 m + range_offset; 'auto' uses that.

stop_source:=classical stops on the classical radar point cloud of the same raw frames instead
(radar/classical/obstacles; obstacles.launch.py, classical:=true): physical ranges, no range
offset, a near zone of classical_min_depth (0.20 m) only, so 'auto' is a plain 0.60 m. Its points
are the strongest reflecting points, which need not be the obstacle's nearest face (a corner
reflector reflects from its inner corner). classical:=true with the depth source records both.

Starts:
- radar_navigation's base.launch.py, unmodified (base:=true): the guarded OpenCR base
  (base_watchdog, dry unless actuate:=true), the coordinate adapter (/odom, odom TF) and the URDF;
- obstacles.launch.py (radar_depth, depth_obstacles, radar_node as /radar_front, radar mount TF,
  optional viewer), its occupancy in odom when the base runs;
- depth_approach: the approach-and-stop controller, publishing /radar/cmd_vel_safe.
Nothing moves until an operator holds the enable lease (ros2 run radar_depth_navigation
approach_go), and then only with actuate:=true. Do not run radar_navigation's drive.launch.py,
system.launch.py, radar_control or teleop alongside: they own the same radar, base or topics.
Takes obstacles.launch.py's and depth.launch.py's arguments too (viewer:=true, ...).
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    base = arg('base').lower() == 'true'
    if not base and arg('actuate').lower() == 'true':
        raise ValueError('actuate:=true needs base:=true')
    fixed = 'odom' if base else 'base_footprint'
    offset = float(arg('range_offset'))
    floor_gap = 0.60 + offset          # the obstacle is still >= one depth step beyond min_depth there
    stop_gap = floor_gap if arg('stop_gap') == 'auto' else float(arg('stop_gap'))
    if stop_gap < floor_gap - 1e-6 and arg('stop_source') == 'depth':
        raise ValueError(f'stop_gap {stop_gap:.2f} m: the obstacle would fall into the ignored near zone '
                         f'(min_depth) before the stop; the least is 0.60 + range_offset = {floor_gap:.2f} m')
    source = arg('stop_source')
    if source not in ('depth', 'classical'):
        raise ValueError(f'stop_source must be depth or classical, not {source!r}')
    classical = source == 'classical' or arg('classical').lower() == 'true'
    near = float(arg('min_depth'))
    if source == 'classical':
        near = float(arg('classical_min_depth'))
        stop_gap = 0.60 if arg('stop_gap') == 'auto' else float(arg('stop_gap'))
        if stop_gap < near + 0.10:
            raise ValueError(f'stop_gap {stop_gap:.2f} m is too close to the ignored zone ({near:.2f} m)')
    start_gap = stop_gap + 0.20 if arg('start_gap') == 'auto' else float(arg('start_gap'))
    here = Path(get_package_share_directory('radar_depth_navigation'))/'launch'
    actions = []
    if base:
        robot = Path(get_package_share_directory('radar_navigation'))/'launch'
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(robot/'base.launch.py')),
                                                launch_arguments={'actuate': arg('actuate')}.items()))
    actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(here/'obstacles.launch.py')),
                                            launch_arguments={'fixed_frame': fixed,
                                                              'classical': str(classical).lower()}.items()))
    approach = Node(package='radar_depth_navigation', executable='depth_approach', name='depth_approach',
        output='screen', parameters=[{
            'input_topic': f'radar/{source}/obstacles' if source == 'classical' else 'radar/depth/obstacles',
            'fixed_frame': fixed, 'speed': float(arg('speed')), 'stop_gap': stop_gap,
            'start_gap': start_gap, 'max_travel': float(arg('max_travel')),
            'half_width': float(arg('half_width')), 'min_depth': near,
            'avoid': arg('avoid').lower() == 'true', 'avoid_distance': float(arg('avoid_distance')),
            'avoid_clear': float(arg('avoid_clear')), 'turn_rate': float(arg('turn_rate')),
            'avoid_side': arg('avoid_side')}])
    actions += [RegisterEventHandler(OnProcessExit(target_action=approach,
                    on_exit=[EmitEvent(event=Shutdown(reason='depth_approach exited'))])),
                approach,
                LogInfo(msg=('approach: base ' + ('ACTUATED' if arg('actuate').lower() == 'true' else 'dry')
                             if base else 'approach: no base, gap monitor only')
                        + f'; stops on the {source} cloud' + (' (classical cloud recorded too)' if classical
                                                                  and source == 'depth' else '')
                        + f'; stop {stop_gap:.2f} m, start beyond {start_gap:.2f} m'
                        + (f' (calibrated +{offset:.2f} m)' if source == 'depth' else ' (physical ranges)')
                        + ('; then AVOID' if arg('avoid').lower() == 'true' else ''))]
    return actions


def generate_launch_description():
    defaults = dict(
        base='true',          # false: no base or odometry; depth_approach only reports the gap
        actuate='false',      # base_watchdog: true lets the motors turn (supervised floor runs only)
        speed='0.05',         # m/s, straight ahead (base_watchdog caps it at 0.05 by default)
        # m between the robot's front and the obstacle when it stops (true distance); auto = the
        # least that keeps the obstacle a depth step outside min_depth: 0.60 + range_offset
        stop_gap='auto',
        # m from the radar; nearer returns ignored (false while moving, 2026-11-16). The same
        # argument sets obstacles.launch.py's depth_obstacles, so the occupancy grid ignores it too.
        min_depth='0.45',
        start_gap='auto',     # m; a run starts only if the corridor is clear beyond this; auto = stop_gap + 0.20
        # m added to the model's obstacle distances (obstacles.launch.py, declared here too so the
        # gaps above can follow it): it reads 0.14-0.17 m short (tape, 2026-11-16). 0 = model's own.
        range_offset='0.15',
        max_travel='1.0',     # m per run, by odometry: the backstop if the model misses the obstacle
        half_width='0.26',    # m; corridor half-width: robot 0.16 + 0.10 margin
        # m; obstacles.launch.py's floor cut (its default too since 2026-11-16): from the
        # 2026-11-16 mount the model draws floor at the edges of its view up to 0.14 m high.
        min_height='0.15',
        # m; depth.launch.py's motion notch: while odometry shows motion, non-zero-Doppler energy
        # closer than this is attenuated x0.1 before the model. Tuned offline on floor runs 5 and 6
        # (2026-11-16): occupancy grid median error while driving 0.00 / -0.20 m vs -0.40 / -0.50 m
        # without; 0.91 m gave -0.10 / -0.30 m. 0 turns it off.
        motion_notch_m='1.04',
        avoid='false',          # true: after the obstacle stop, turn toward the free side and drive on
        avoid_distance='0.6',   # m driven along the new heading, with the same stop rule
        avoid_clear='1.0',      # m the corridor must be clear along the new heading (planned, then checked)
        turn_rate='0.2',        # rad/s turning in place (base_watchdog caps it at 0.2 by default)
        avoid_side='auto',      # auto: the smaller clear turn; left / right: only that side (turns up to 90 deg)
        # depth: stop on the learned depth (radar/depth/obstacles); classical: on the classical radar
        # point cloud of the same frames (radar/classical/obstacles; stop_gap auto = 0.60 m)
        stop_source='depth',
        classical='false',      # true: run the classical cloud and its grid (/radar_classical) as well
        classical_min_depth='0.20')  # m from the radar; obstacles.launch.py's, and the approach's with classical
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
        OpaqueFunction(function=setup)])
