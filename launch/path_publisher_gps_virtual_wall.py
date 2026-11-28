from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

import os


def generate_launch_description():
    config_file = os.path.join(
        get_package_share_directory('path_smoother'),
        'config',
        'path_publisher_gps_virtual_wall.yaml',
    )

    return LaunchDescription([
        Node(
            package='path_smoother',
            executable='path_publisher_gps_virtual_wall',
            name='path_publisher_gps_virtual_wall',
            output='screen',
            parameters=[config_file],
        ),
    ])
