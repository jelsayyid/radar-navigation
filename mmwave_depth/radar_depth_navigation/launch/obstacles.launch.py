"""Step 2: learned depth -> obstacles -> radar_navigation's ageing occupancy. Stationary only.

Starts depth.launch.py (radar mount TF + radar_depth, with all its arguments), depth_obstacles,
and radar_navigation's unmodified radar_node as /radar_front. Those are the topics its reactive
controller (/radar_front/points) and the Nav2 local costmap (/radar_front/occupancy) read.
Starts no motor, base or control nodes. Owns the radar, like depth.launch.py.

classical:=true (depth.launch.py's argument) adds the classical radar point cloud of the same raw
frames, side by side with the learned depth:
- radar_node as /radar_classical on radar/classical/points, set up like radar_navigation's
  pipeline for the radar's own cloud (its filter, confirmations 1): /radar_classical/occupancy;
- classical_obstacles (depth_obstacles on radar/classical/points -> radar/classical/obstacles),
  for depth_approach with stop_source:=classical: no floor cut by default (a CFAR cloud has no
  floor returns to speak of; radar_navigation keeps z >= -0.2 m), no range offset, and a near
  zone of classical_min_depth only.

scan:=true adds depth_scan: radar/depth/scan, a sensor_msgs/LaserScan with one beam per depth-map
column, each the nearest obstacle under the same thresholds as depth_obstacles (min_height,
max_height, max_range, min_depth, range_offset). It is the input for 2D SLAM (slam_toolbox,
Cartographer). scan_viewer:=true also starts depth_scan, plus a light browser view of the scan at
http://localhost:scan_viewer_port (8766). Both are optional: their exit does not stop the radar.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    obstacles = Node(package='radar_depth_navigation', executable='depth_obstacles',
        name='depth_obstacles', output='screen', parameters=[{
            'min_height': float(arg('min_height')), 'max_height': float(arg('max_height')),
            'max_range': float(arg('max_range')), 'min_depth': float(arg('min_depth')),
            'range_offset': float(arg('range_offset')),
            'voxel': float(arg('voxel'))}])
    occupancy = Node(package='radar_navigation', executable='radar_node', namespace='radar_front',
        output='screen', parameters=[{
            'input_topic': '/radar/depth/obstacles', 'frame_id': 'radar_link',
            'fixed_frame': arg('fixed_frame'), 'confirmations': int(arg('confirmations')),
            # Depth maps arrive about 0.3 s after capture; the default 0.3 s would drop most.
            'max_frame_age': float(arg('max_frame_age'))}])
    processes = [obstacles, occupancy]
    if arg('classical').lower() == 'true':
        processes.append(Node(package='radar_depth_navigation', executable='depth_obstacles',
            name='classical_obstacles', output='screen', parameters=[{
                'input_topic': 'radar/classical/points', 'output_topic': 'radar/classical/obstacles',
                'min_height': float(arg('classical_min_height')), 'max_height': float(arg('max_height')),
                'max_range': float(arg('max_range')), 'min_depth': float(arg('classical_min_depth')),
                'range_offset': 0.0, 'voxel': float(arg('voxel'))}],
            remappings=[('radar/depth/obstacle_labels', 'radar/classical/obstacle_labels'),
                        ('radar/depth/obstacle_status', 'radar/classical/obstacle_status')]))
        processes.append(Node(package='radar_navigation', executable='radar_node', namespace='radar_classical',
            output='screen', parameters=[{
                'input_topic': '/radar/classical/points', 'frame_id': 'radar_link',
                'fixed_frame': arg('fixed_frame'), 'confirmations': int(arg('classical_confirmations')),
                'max_frame_age': float(arg('max_frame_age'))}]))
    optional = []
    if 'true' in (arg('scan').lower(), arg('scan_viewer').lower()):
        optional.append(Node(package='radar_depth_navigation', executable='depth_scan',
            name='depth_scan', output='screen', parameters=[{
                'bundle': arg('bundle'),
                'min_height': float(arg('min_height')), 'max_height': float(arg('max_height')),
                'max_range': float(arg('max_range')), 'min_depth': float(arg('min_depth')),
                'range_offset': float(arg('range_offset'))}]))
    if arg('scan_viewer').lower() == 'true':
        optional.append(Node(package='radar_depth_navigation', executable='scan_viewer',
            name='scan_viewer', output='screen', parameters=[{'port': int(arg('scan_viewer_port'))}]))
    required = [RegisterEventHandler(OnProcessExit(target_action=process,
        on_exit=[EmitEvent(event=Shutdown(reason='required depth obstacle process exited'))]))
        for process in processes]
    return [*required, *processes, *optional]


def generate_launch_description():
    share = Path(get_package_share_directory('radar_depth_navigation'))
    defaults = dict(
        # m above the floor; lower returns are the floor. 0.15: from the 2026-11-16 mount the model
        # draws floor up to 0.14 m high at the edges of its view.
        min_height='0.15',
        max_height='1.0',       # m; higher returns are overhead (the robot passes under them)
        max_range='8.0',        # m from the radar, horizontally
        # m from the radar; nearer would-be obstacles are ignored: while the robot moves the model
        # returns hundreds of false ones there (2026-11-16). 0 keeps them. approach.launch.py's
        # min_depth is this same argument, so the grid and the approach controller ignore one zone.
        min_depth='0.45',
        # m added to every published obstacle's distance from the radar: the model reads obstacles
        # 0.14-0.17 m short (tape, 2026-11-16, 0.7-1.6 m). Filter decisions keep the model's own
        # distances, so min_depth above is still the model's. 0 publishes the model's distances.
        range_offset='0.15',
        voxel='0.05',           # m; one obstacle point per cube, so radar_node's Python loop stays light
        fixed_frame='base_footprint',  # occupancy frame; base_footprint is valid while stationary only
        # radar_node: detections of a 0.15 m voxel within 0.5 s before it counts. 2 drops the model's
        # single-frame false returns while moving (2026-11-16 run bags).
        confirmations='2',
        max_frame_age='0.6',    # radar_node: s from capture to processing before a frame is dropped
        classical='false',      # depth.launch.py's: true adds the classical point cloud, grid and obstacles
        # classical_obstacles (stop_source:=classical): m above the floor; -0.2 = radar_navigation's
        # min_z for the radar's own cloud. A corner reflector on the floor sits at ~0.15 m.
        classical_min_height='-0.2',
        classical_min_depth='0.20',    # m from the radar; the CFAR cloud has no near false returns to hide
        classical_confirmations='1',   # /radar_classical radar_node: 1, radar_navigation's default for its own cloud
        scan='false',           # true adds depth_scan: radar/depth/scan (LaserScan) for 2D SLAM
        scan_viewer='false',    # true adds depth_scan and its browser view at http://localhost:scan_viewer_port
        scan_viewer_port='8766')
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/depth.launch.py'))),
        OpaqueFunction(function=setup)])
