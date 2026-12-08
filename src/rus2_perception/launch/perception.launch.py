from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    detector = Node(
        package='rus2_perception',
        executable='color_detector',
        name='color_detector',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'target_frame': 'map',
            'object_height': 0.1,
            'min_area': 60.0,
            'max_range': 4.0,
        }],
    )
    return LaunchDescription([detector])
