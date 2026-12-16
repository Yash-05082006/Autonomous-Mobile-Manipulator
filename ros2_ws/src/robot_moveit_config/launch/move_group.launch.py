import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def load_yaml(path):
    with open(path, 'r') as f:
        return yaml.safe_load(f)


def generate_launch_description():
    pkg_moveit = get_package_share_directory('robot_moveit_config')
    pkg_desc = get_package_share_directory('robot_description')

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')

    xacro_file = os.path.join(pkg_desc, 'urdf', 'robot.urdf.xacro')
    srdf_file = os.path.join(pkg_moveit, 'config', 'robot.srdf')
    rviz_config = os.path.join(pkg_moveit, 'rviz', 'moveit.rviz')

    robot_description = {
        'robot_description': ParameterValue(Command(['xacro ', xacro_file]), value_type=str)
    }
    with open(srdf_file, 'r') as f:
        robot_description_semantic = {'robot_description_semantic': f.read()}

    kinematics_yaml = {'robot_description_kinematics': load_yaml(os.path.join(pkg_moveit, 'config', 'kinematics.yaml'))}
    joint_limits_yaml = {'robot_description_planning': load_yaml(os.path.join(pkg_moveit, 'config', 'joint_limits.yaml'))}
    ompl_yaml = {'ompl': load_yaml(os.path.join(pkg_moveit, 'config', 'ompl_planning.yaml'))}
    controllers_yaml = load_yaml(os.path.join(pkg_moveit, 'config', 'moveit_controllers.yaml'))

    moveit_params = [
        robot_description,
        robot_description_semantic,
        kinematics_yaml,
        joint_limits_yaml,
        ompl_yaml,
        controllers_yaml,
        {
            'use_sim_time': use_sim_time,
            'planning_pipelines': ['ompl'],
            'default_planning_pipeline': 'ompl',
            'moveit_manage_controllers': False,
            'trajectory_execution.allowed_execution_duration_scaling': 2.0,
            'trajectory_execution.allowed_goal_duration_margin': 1.0,
            'trajectory_execution.allowed_start_tolerance': 0.05,
        },
    ]

    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=moveit_params,
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            {'use_sim_time': use_sim_time},
        ],
        condition=IfCondition(use_rviz),
    )

    station_scene_node = Node(
        package='robot_moveit_config',
        executable='station_collision_scene.py',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        move_group_node,
        station_scene_node,
        rviz_node,
    ])
