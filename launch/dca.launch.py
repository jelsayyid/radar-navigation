"""Raw radar streaming through the DCA1000: measured radar mount TF + dca1000_driver.

Starts no motor, base, perception or control nodes. Owns the radar's command port, so do not
run it alongside system.launch.py / awr1843_driver, radar_viewer or capture_raw.py.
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


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    driver = Node(package='radar_navigation', executable='dca1000_driver', name='dca1000_driver',
        output='screen', parameters=[{
            'cfg_file': arg('cfg_file'), 'cli_port': arg('cli_port'),
            'publish_raw': arg('publish_raw').lower() == 'true',
            'angle_sign': int(arg('angle_sign'))}])
    actions = [RegisterEventHandler(OnProcessExit(target_action=driver,
        on_exit=[EmitEvent(event=Shutdown(reason='dca1000_driver exited'))])), driver]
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
    share = Path(get_package_share_directory('radar_navigation'))
    defaults = dict(cfg_file=str(share/'config/awr1843_raw.cfg'), cli_port='',
        mount_file=str(share/'config/radar_mount.yaml'),
        radar_tf='true',       # false when another launch already publishes base_footprint -> radar_link
        publish_raw='true',    # every complete frame on radar/raw_iq, for ros2 bag
        angle_sign='1')        # flip to -1 if the reflector check shows left and right swapped
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
        OpaqueFunction(function=setup)])
