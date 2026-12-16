"""Start Gazebo Harmonic with the warehouse world, spawn the AMR and bridge topics to ROS 2.

Launch arguments (defaults from config/simulation.yaml):
  world        world file name in share/autocobots_gazebo/worlds or an absolute path
  headless     true -> run the Gazebo server only (no GUI), with headless rendering for the LiDAR
  spawn_x/y/z/yaw  initial robot pose in the Gazebo world frame
  robot_params_file  robot geometry/sensor YAML passed to the xacro model
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _load_defaults(pkg_share: str) -> dict:
    path = os.path.join(pkg_share, 'config', 'simulation.yaml')
    with open(path, 'r', encoding='utf-8') as f:
        return yaml.safe_load(f)


def _resolve_world(pkg_share: str, world: str) -> str:
    if os.path.isabs(world):
        candidate = world
    else:
        candidate = os.path.join(pkg_share, 'worlds', world)
    if not os.path.isfile(candidate):
        raise FileNotFoundError(f'World file not found: {candidate}')
    return candidate


def _launch_gazebo(context, pkg_share):
    world = _resolve_world(pkg_share, LaunchConfiguration('world').perform(context))
    headless = LaunchConfiguration('headless').perform(context).lower() in ('1', 'true', 'yes')

    # -r: start running immediately. -s: server only. --headless-rendering: EGL
    # offscreen rendering so gpu_lidar works without a display.
    gz_args = f'-r -s --headless-rendering {world}' if headless else f'-r {world}'

    gz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
    )
    return [LogInfo(msg=f'[autocobots_gazebo] world={world} headless={headless}'), gz_launch]


def generate_launch_description():
    pkg_share = get_package_share_directory('autocobots_gazebo')
    description_share = get_package_share_directory('autocobots_description')
    defaults = _load_defaults(pkg_share)
    spawn = defaults['spawn']

    declare_args = [
        DeclareLaunchArgument('world', default_value=str(defaults['world'])),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('robot_name', default_value=str(defaults['robot_name'])),
        DeclareLaunchArgument('spawn_x', default_value=str(spawn['x'])),
        DeclareLaunchArgument('spawn_y', default_value=str(spawn['y'])),
        DeclareLaunchArgument('spawn_z', default_value=str(spawn['z'])),
        DeclareLaunchArgument('spawn_yaw', default_value=str(spawn['yaw'])),
        DeclareLaunchArgument(
            'robot_params_file',
            default_value=os.path.join(description_share, 'config', 'robot.yaml')),
    ]

    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(description_share, 'launch', 'description.launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'robot_params_file': LaunchConfiguration('robot_params_file'),
        }.items(),
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_autocobot',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-name', LaunchConfiguration('robot_name'),
            '-x', LaunchConfiguration('spawn_x'),
            '-y', LaunchConfiguration('spawn_y'),
            '-z', LaunchConfiguration('spawn_z'),
            '-Y', LaunchConfiguration('spawn_yaw'),
        ],
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_bridge',
        output='screen',
        parameters=[{
            'config_file': os.path.join(pkg_share, 'config', 'bridge.yaml'),
            'use_sim_time': True,
        }],
    )

    return LaunchDescription(declare_args + [
        OpaqueFunction(function=_launch_gazebo, args=[pkg_share]),
        robot_state_publisher,
        spawn_robot,
        bridge,
    ])
