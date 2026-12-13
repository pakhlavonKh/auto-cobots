"""Launch the 2D person detector.

    ros2 launch autocobots_detection person_detector.launch.py
    ros2 launch autocobots_detection person_detector.launch.py model_path:=/path/model.onnx debug_image:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _node(context):
    params = os.path.join(get_package_share_directory('autocobots_detection'),
                          'config', 'person_detector.yaml')
    overrides = {
        'use_sim_time': LaunchConfiguration('use_sim_time').perform(context).lower()
        in ('1', 'true', 'yes'),
        'publish_debug_image': LaunchConfiguration('debug_image').perform(context).lower()
        in ('1', 'true', 'yes'),
    }
    model_path = LaunchConfiguration('model_path').perform(context).strip()
    if model_path:       # empty keeps the YAML default (repository models/exported/)
        overrides['model_path'] = os.path.abspath(os.path.expanduser(model_path))
    return [Node(package='autocobots_detection', executable='person_detector',
                 name='person_detector', output='screen', parameters=[params, overrides])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('model_path', default_value='',
                              description='ONNX model ("" = models/exported/person_detector.onnx)'),
        DeclareLaunchArgument('debug_image', default_value='false',
                              description='also publish /perception/detections_2d/image'),
        OpaqueFunction(function=_node),
    ])
