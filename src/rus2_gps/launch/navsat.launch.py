"""Launch the map-frame odometry bridge and navsat_transform_node.

This is additive: it does not touch SLAM, Nav2, perception or the mission.
SLAM keeps ownership of ``map -> odom``; the bridge only republishes the
composed ``map -> base_footprint`` pose as ``/odometry/filtered``.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('rus2_gps')
    params = os.path.join(pkg, 'config', 'gps_origin.yaml')

    bridge = Node(
        package='rus2_gps',
        executable='map_odom_bridge',
        name='map_odom_bridge',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    navsat = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform_node',
        output='screen',
        parameters=[params],
        remappings=[
            ('gps/fix', '/gps/fix'),
            ('odometry/filtered', '/odometry/filtered'),
        ],
    )

    return LaunchDescription([bridge, navsat])
