import os
from glob import glob

from setuptools import setup

package_name = 'rus2_gps'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='johirulislamniloy1@gmail.com',
    description='GPS target conversion and map-frame odometry bridge.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'map_odom_bridge = rus2_gps.map_odom_bridge:main',
            'gps_roundtrip = rus2_gps.gps_roundtrip:main',
        ],
    },
)
