"""Raw I/Q radar streaming: measured radar mount TF + radar_iq_driver (+ radar_iq_viewer).

Starts no motor, base, perception or control nodes. viewer:=true also starts the browser viewer
(subscriber only) at http://localhost:8765. Owns the radar's command port, so do not
run it alongside radar-iq-record, capture_raw.py or any older radar driver or viewer.
"""
import math
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from radar_iq.capture import DEFAULT_CFG


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    driver = Node(package='radar_iq_ros', executable='radar_iq_driver', name='radar_iq_driver',
        output='screen', parameters=[{
            'cfg_file': arg('cfg_file'), 'cli_port': arg('cli_port'),
            'publish_raw': arg('publish_raw').lower() == 'true',
            'angle_sign': int(arg('angle_sign'))}])
    actions = [RegisterEventHandler(OnProcessExit(target_action=driver,
        on_exit=[EmitEvent(event=Shutdown(reason='radar_iq_driver exited'))])), driver]
    if arg('viewer').lower() == 'true':
        actions.append(Node(package='radar_iq_ros', executable='radar_iq_viewer', name='radar_iq_viewer',
                            output='screen', parameters=[{'port': int(arg('viewer_port'))}]))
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
    share = Path(get_package_share_directory('radar_iq_ros'))
    defaults = dict(cfg_file=str(DEFAULT_CFG), cli_port='',
        mount_file=str(share/'config/radar_mount.yaml'),
        radar_tf='true',       # false when another launch already publishes base_footprint -> radar_link
        publish_raw='true',    # every complete frame on radar/raw_iq, for ros2 bag
        angle_sign='1',        # flip to -1 if the reflector check shows left and right swapped
        viewer='false',        # true: also serve the browser viewer
        viewer_port='8765')
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
        OpaqueFunction(function=setup)])
