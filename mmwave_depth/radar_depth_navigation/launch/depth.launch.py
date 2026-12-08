"""Learned radar depth: measured radar mount TF + radar_depth (trained mmWave model on raw I/Q).

Stationary sensing only: starts no motor, base, perception or control nodes. Owns the radar's
command port and the DCA1000 link, so do not run it alongside radar_navigation's
system.launch.py or dca.launch.py, radar_viewer or the bundle's live_depth.py. The radar mount
is radar_navigation's measured one (config/radar_mount.yaml), shared by both stacks.
"""
import math
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    depth = Node(package='radar_depth_navigation', executable='radar_depth', name='radar_depth',
        output='screen', additional_env={'RADAR_DEPTH_PYTHON': os.path.expanduser(arg('python'))},
        parameters=[{'bundle': os.path.expanduser(arg('bundle')), 'prefer': arg('prefer'),
                     'cli_port': arg('cli_port'), 'ego_doppler': arg('ego_doppler').lower() == 'true',
                     'record_raw': arg('record_raw'), 'motion_notch_m': float(arg('motion_notch_m')),
                     'classical_cloud': arg('classical').lower() == 'true',
                     'classical_loops': int(arg('classical_loops'))}])
    actions = [RegisterEventHandler(OnProcessExit(target_action=depth,
        on_exit=[EmitEvent(event=Shutdown(reason='radar_depth exited'))])), depth]
    if arg('viewer').lower() == 'true':
        # Subscriber-only browser viewer; optional, so its exit does not stop the radar.
        actions.append(Node(package='radar_depth_navigation', executable='depth_viewer',
            name='depth_viewer', output='screen', parameters=[{'port': int(arg('viewer_port'))}]))
    if arg('radar_tf').lower() == 'true':
        mount = yaml.safe_load(Path(arg('mount_file')).read_text())
        keys = ('x', 'y', 'z', 'roll_deg', 'pitch_deg', 'yaw_deg')
        if not mount.get('measured') or not all(math.isfinite(float(mount[k])) for k in keys):
            raise ValueError('A measured, finite radar mount is required')
        actions.append(Node(package='tf2_ros', executable='static_transform_publisher', name='radar_tf',
            arguments=['--x', str(mount['x']), '--y', str(mount['y']), '--z', str(mount['z']),
                       '--roll', str(math.radians(mount['roll_deg'])),
                       '--pitch', str(math.radians(mount['pitch_deg'])),
                       '--yaw', str(math.radians(mount['yaw_deg'])),
                       '--frame-id', 'base_footprint', '--child-frame-id', 'radar_link']))
    return actions


def generate_launch_description():
    robot_config = Path(get_package_share_directory('radar_navigation'))/'config'
    defaults = dict(
        # Exported model bundle; other model versions sit next to it in ~/mmwave_depth.
        bundle='~/mmwave_depth/radar0_default_18h_32835901_step264329',
        python='~/mmwave_ros_env/bin/python3',  # numpy 1.26 + onnxruntime-gpu + xwr, on ROS Humble
        prefer='auto',          # onnxruntime: auto = CUDA, else CPU (seconds per frame)
        cli_port='',            # radar command port; empty = the XDS110's interface 00
        mount_file=str(robot_config/'radar_mount.yaml'),
        radar_tf='true',        # false when another launch already publishes base_footprint -> radar_link
        viewer='false',         # true: browser viewer (depth, filter, occupancy) at http://localhost:viewer_port
        viewer_port='8765',
        ego_doppler='false',    # true: remove the robot's own motion (from /odom) from the chirps before the model
        record_raw='',          # directory: save every raw frame the model uses, with time and odometry speed
        motion_notch_m='0.0',   # >0: while moving (odometry), attenuate non-zero Doppler nearer than this (0.91 tuned)
        # true: also publish radar/classical/points, a classical radar point cloud (FFT + CFAR, like
        # the radar's demo firmware) of the same raw frames; obstacles.launch.py then grids it too
        classical='false',
        classical_loops='0')    # chirp loops the classical cloud uses; 0 = all 64 (16 ~ the firmware's Doppler)
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
        OpaqueFunction(function=setup)])
