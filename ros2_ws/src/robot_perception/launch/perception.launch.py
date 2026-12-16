import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_perc = get_package_share_directory('robot_perception')
    params = os.path.join(pkg_perc, 'config', 'perception_params.yaml')

    return LaunchDescription([
        Node(
            package='robot_perception',
            executable='box_detector',
            name='box_detector',
            output='screen',
            parameters=[params],
        ),
    ])
