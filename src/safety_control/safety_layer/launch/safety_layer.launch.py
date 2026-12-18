"""Launch the deterministic safety layer on its own (navigation.launch.py also starts it)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory('autocobots_safety_layer'),
                                  'config', 'safety_layer.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('use_risk', default_value='false',
                              description='Cap/stop on /safety/risk (needs the risk node, #45)'),
        Node(
            package='autocobots_safety_layer',
            executable='safety_layer',
            name='safety_layer',
            output='screen',
            parameters=[LaunchConfiguration('params_file'),
                        {'use_sim_time': LaunchConfiguration('use_sim_time'),
                         'use_risk': ParameterValue(LaunchConfiguration('use_risk'),
                                                    value_type=bool)}],
        ),
    ])
