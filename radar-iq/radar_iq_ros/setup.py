from glob import glob

from setuptools import find_packages, setup

setup(
    name='radar_iq_ros', version='0.1.0', packages=find_packages(),
    package_data={'radar_iq_ros': ['viewer_page.html']},
    install_requires=['setuptools'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/radar_iq_ros']),
                ('share/radar_iq_ros', ['package.xml']),
                ('share/radar_iq_ros/launch', glob('launch/*.launch.py')),
                ('share/radar_iq_ros/config', glob('config/*'))],
    entry_points={'console_scripts': ['radar_iq_driver=radar_iq_ros.driver_node:main',
                                      'radar_iq_viewer=radar_iq_ros.viewer_node:main']})
