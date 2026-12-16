import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_sim = get_package_share_directory('robot_simulation')
    pkg_nav = get_package_share_directory('robot_navigation')
    pkg_moveit = get_package_share_directory('robot_moveit_config')
    pkg_perc = get_package_share_directory('robot_perception')
    pkg_mission = get_package_share_directory('robot_mission')

    default_world = os.path.join(pkg_sim, 'worlds', 'warehouse.sdf')
    mission_params = os.path.join(pkg_mission, 'config', 'mission_params.yaml')

    gz_args = LaunchConfiguration('gz_args')
    use_rviz = LaunchConfiguration('use_rviz')
    start_mission = LaunchConfiguration('start_mission')

    return LaunchDescription([
        DeclareLaunchArgument(
            'gz_args',
            default_value=f'-r {default_world}',
            description='Gazebo Harmonic arguments (default launches GUI unpaused)',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='false',
            description='Launch RViz2 for Nav2 visualization',
        ),
        DeclareLaunchArgument(
            'start_mission',
            default_value='true',
            description='Automatically start autonomous mission node',
        ),
        DeclareLaunchArgument(
            'wsl_gpu_gui',
            default_value='false',
            description='Accelerate only the Gazebo window on WSLg using Mesa D3D12',
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_sim, 'launch', 'simulation.launch.py')
            ),
            launch_arguments={
                'gz_args': gz_args,
                'wsl_gpu_gui': LaunchConfiguration('wsl_gpu_gui'),
            }.items(),
        ),

        TimerAction(
            period=3.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(pkg_nav, 'launch', 'navigation.launch.py')
                    ),
                    launch_arguments={'use_rviz': use_rviz}.items(),
                ),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(pkg_moveit, 'launch', 'move_group.launch.py')
                    ),
                    launch_arguments={'use_rviz': 'false'}.items(),
                ),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(pkg_perc, 'launch', 'perception.launch.py')
                    ),
                ),
            ],
        ),

        TimerAction(
            period=5.0,
            actions=[
                Node(
                    package='robot_mission',
                    executable='mission_node',
                    output='screen',
                    parameters=[mission_params],
                    condition=IfCondition(start_mission),
                )
            ],
        ),
    ])
