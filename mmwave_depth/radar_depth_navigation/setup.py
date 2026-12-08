from glob import glob

from setuptools import find_packages, setup

setup(
    name='radar_depth_navigation', version='0.1.0', packages=find_packages(exclude=['tests']),
    install_requires=['setuptools', 'numpy'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/radar_depth_navigation']),
        ('share/radar_depth_navigation', ['package.xml', 'README.md', 'PROGRESS.md']),
        ('share/radar_depth_navigation/launch', glob('launch/*.launch.py')),
        ('share/radar_depth_navigation/web', ['web/viewer.html', 'web/scan_viewer.html']),
        ('share/radar_depth_navigation/config', glob('config/*.yaml')),
        # Shell wrapper: runs radar_depth_navigation.node in the model's Python environment.
        ('lib/radar_depth_navigation', ['scripts/radar_depth'])],
    entry_points={'console_scripts': [
        'depth_obstacles=radar_depth_navigation.obstacle_node:main',
        'depth_scan=radar_depth_navigation.scan_node:main',
        'scan_viewer=radar_depth_navigation.scan_viewer_node:main',
        'depth_approach=radar_depth_navigation.approach_node:main',
        'approach_go=radar_depth_navigation.approach_go:main',
        'drive_teleop=radar_depth_navigation.drive_teleop:main',
        'depth_viewer=radar_depth_navigation.viewer_node:main']})
