from glob import glob
from setuptools import find_packages, setup

setup(
    name='elevator_imu_monitor',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/elevator_imu_monitor']),
        ('share/elevator_imu_monitor', ['package.xml', 'README.md']),
        ('share/elevator_imu_monitor/config', glob('config/*.yaml')),
        ('share/elevator_imu_monitor/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='user27',
    maintainer_email='user27@example.com',
    description='Independent IMU-based elevator motion observation.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'monitor = elevator_imu_monitor.node:main',
    ]},
)
