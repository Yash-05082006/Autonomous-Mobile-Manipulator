import os
import shlex
from uuid import uuid4

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    Shutdown,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def shutdown_on_gazebo_exit(event, context):
    if context.is_shutdown:
        return []
    return [Shutdown(reason=f'{event.process_name} exited')]


def launch_wsl_server(context):
    # Launch owns the server process directly so Ctrl-C cannot leave a world running.
    args = shlex.split(LaunchConfiguration('gz_args').perform(context))
    return [ExecuteProcess(
        cmd=['gz', 'sim', '-s', *args, '--force-version', '8'],
        name='gazebo_server',
        output='screen',
        on_exit=shutdown_on_gazebo_exit,
    )]


def generate_launch_description():
    pkg_sim = get_package_share_directory('robot_simulation')
    pkg_desc = get_package_share_directory('robot_description')
    pkg_ctrl = get_package_share_directory('robot_control')
    pkg_ros_gz = get_package_share_directory('ros_gz_sim')

    world_file = os.path.join(pkg_sim, 'worlds', 'warehouse.sdf')
    models_dir = os.path.join(pkg_sim, 'models')
    bridge_cfg = os.path.join(pkg_sim, 'config', 'bridge.yaml')
    xacro_file = os.path.join(pkg_desc, 'urdf', 'robot.urdf.xacro')

    gz_args = LaunchConfiguration('gz_args')
    wsl_gpu_gui = IfCondition(LaunchConfiguration('wsl_gpu_gui'))

    declare_gz_args = DeclareLaunchArgument(
        'gz_args',
        default_value=f'-r {world_file}',
        description='Arguments passed to gz_sim (use "-r" to start unpaused)',
    )

    set_gz_resource = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=models_dir,
    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': gz_args}.items(),
        condition=UnlessCondition(LaunchConfiguration('wsl_gpu_gui')),
    )

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
    )

    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{
            'config_file': bridge_cfg,
            'use_sim_time': True,
        }],
    )

    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-world', 'warehouse',
            '-topic', 'robot_description',
            '-name', 'autonomous_mobile_manipulator',
            '-x', '-2.5',
            '-y', '0.0',
            '-z', '0.0',
            '-Y', '0.0',
        ],
    )

    spawn_deadline = TimerAction(
        period=30.0,
        actions=[
            LogInfo(msg='Robot spawn timed out waiting for the Gazebo warehouse.'),
            Shutdown(reason='Robot spawn timed out'),
        ],
    )

    controllers_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ctrl, 'launch', 'controllers.launch.py')
        )
    )

    def on_spawn_exit(event, context):
        spawn_deadline.cancel()
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return [
                LogInfo(msg=f'Robot spawn failed (exit code {event.returncode}).'),
                Shutdown(reason='Robot spawn failed'),
            ]
        return [controllers_launch]

    handle_spawn_exit = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_entity,
            on_exit=on_spawn_exit,
        )
    )

    return LaunchDescription([
        declare_gz_args,
        DeclareLaunchArgument(
            'wsl_gpu_gui',
            default_value='false',
            description='Use WSLg D3D12 for the Gazebo window and software rendering for sensors',
        ),
        set_gz_resource,
        # The WSL GUI, server, bridge and spawner all run on this host.
        # Use loopback for discovery and isolate each launch from stale worlds.
        SetEnvironmentVariable('GZ_IP', '127.0.0.1', condition=wsl_gpu_gui),
        SetEnvironmentVariable('GZ_PARTITION', f'warehouse-{uuid4().hex}', condition=wsl_gpu_gui),
        GroupAction(actions=[
            SetEnvironmentVariable('GALLIUM_DRIVER', 'llvmpipe', condition=wsl_gpu_gui),
            SetEnvironmentVariable('LP_NUM_THREADS', '4', condition=wsl_gpu_gui),
            gz_sim,
            OpaqueFunction(function=launch_wsl_server, condition=wsl_gpu_gui),
            ExecuteProcess(
                cmd=['gz', 'sim', '-g', '--render-engine-gui', 'ogre'],
                additional_env={'GALLIUM_DRIVER': 'd3d12'},
                name='gazebo_gui',
                output='screen',
                on_exit=shutdown_on_gazebo_exit,
                condition=wsl_gpu_gui,
            ),
        ]),
        robot_state_publisher,
        ros_gz_bridge,
        handle_spawn_exit,
        TimerAction(period=3.0, actions=[spawn_deadline, spawn_entity]),
    ])
