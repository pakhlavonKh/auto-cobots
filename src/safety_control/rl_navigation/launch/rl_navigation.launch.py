"""Launch the safety-gated RL navigation controller node (AC-50)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('autocobots_rl_navigation'),
        'config', 'rl_navigation.yaml',
    )
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('model_path', default_value='',
                              description='Path to exported .onnx or SB3 .zip policy'),
        Node(
            package='autocobots_rl_navigation',
            executable='rl_navigation',
            name='rl_navigation',
            output='screen',
            parameters=[
                ParameterFile(
                    RewrittenYaml(
                        source_file=LaunchConfiguration('params_file'),
                        param_rewrites={'model_path': LaunchConfiguration('model_path')},
                        convert_types=False,
                    ),
                    allow_substs=True,
                ),
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
            ],
        ),
    ])
