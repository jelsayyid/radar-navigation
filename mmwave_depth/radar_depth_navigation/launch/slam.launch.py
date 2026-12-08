"""SLAM baseline: slam_toolbox (async online mapping) on depth_scan's radar/depth/scan.

Starts slam_toolbox only, with config/slam_toolbox_depth.yaml (slam_toolbox's defaults except
what the sensor needs; the file says which). It needs, from other launches:
- radar/depth/scan: obstacles.launch.py scan:=true (or scan_viewer:=true), or depth_scan on a recording;
- odom -> base_footprint TF: radar_navigation's base.launch.py (wheel odometry), or a recording.
It publishes /map and the map -> odom transform. use_sim_time:=true for recordings played with --clock.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('radar_depth_navigation'))
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('params', default_value=str(share / 'config' / 'slam_toolbox_depth.yaml')),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             output='screen', parameters=[LaunchConfiguration('params'),
                                          {'use_sim_time': LaunchConfiguration('use_sim_time')}])])
