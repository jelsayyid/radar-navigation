from setuptools import find_packages, setup

setup(
    name='radar_iq', version='0.1.0', packages=find_packages(exclude=['tests']),
    package_data={'radar_iq.capture': ['configs/*.cfg']},
    install_requires=['setuptools', 'numpy', 'pyserial'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/radar_iq']),
                ('share/radar_iq', ['package.xml'])],
    entry_points={'console_scripts': ['radar-iq-record=radar_iq.capture.record:main']})
