"""Launch MultimodalIntentLSTM trajectory & intent predictor."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('autocobots_prediction_learned')
    default_params = os.path.join(pkg_share, 'config', 'learned_predictor.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Path to learned_predictor YAML parameters file',
        ),
        Node(
            package='autocobots_prediction_learned',
            executable='learned_predictor',
            name='learned_predictor',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
            ],
        ),
    ])
