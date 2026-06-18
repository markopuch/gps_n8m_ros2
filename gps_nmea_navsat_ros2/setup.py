import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'gps_nmea_navsat_ros2'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/params.yaml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='utec',
    maintainer_email='mpuchuri@utec.edu.pe',
    description='ROS 2 package for reading NMEA GPS data and publishing NavSat-related topics.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'nmea_serial_node = gps_nmea_navsat_ros2.nodes.nmea_serial_node:main',
        ],
    },
)
