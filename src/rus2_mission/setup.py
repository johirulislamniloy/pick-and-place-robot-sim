import os
from glob import glob
from setuptools import setup

package_name = 'rus2_mission'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='johirulislamniloy1@gmail.com',
    description='Autonomous colour-sorting mission (Nav2 + Method A grasp).',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mission_node = rus2_mission.mission_node:main',
            'gps_mission_node = rus2_mission.gps_mission_node:main',
        ],
    },
)
