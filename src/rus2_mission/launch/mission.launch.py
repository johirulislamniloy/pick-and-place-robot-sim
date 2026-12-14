from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    mission = Node(
        package='rus2_mission',
        executable='mission_node',
        name='mission_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'order': 'red,blue',
            'staging_dist': 0.75,
            'grasp_dist': 0.44,
            'grasp_bias': 0.013,
            'verify': True,
        }],
    )
    return LaunchDescription([mission])
