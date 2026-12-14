"""Launch metric 3D person detection, optionally together with the 2D detector.

    ros2 launch autocobots_detection person_detector_3d.launch.py            # 2D + 3D
    ros2 launch autocobots_detection person_detector_3d.launch.py with_2d:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    share = get_package_share_directory('autocobots_detection')
    flag = lambda n: LaunchConfiguration(n).perform(context).lower() in ('1', 'true', 'yes')
    actions = []
    if flag('with_2d'):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'person_detector.launch.py')),
            launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time'),
                              'model_path': LaunchConfiguration('model_path'),
                              'debug_image': LaunchConfiguration('debug_image')}.items()))
    actions.append(Node(
        package='autocobots_detection', executable='person_detector_3d',
        name='person_detector_3d', output='screen',
        parameters=[os.path.join(share, 'config', 'person_detector_3d.yaml'),
                    {'use_sim_time': flag('use_sim_time'),
                     'publish_source_topics': flag('source_topics')}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('with_2d', default_value='true'),
        DeclareLaunchArgument('model_path', default_value=''),
        DeclareLaunchArgument('debug_image', default_value='false'),
        DeclareLaunchArgument('source_topics', default_value='false',
                              description='also publish /perception/detections_3d/{camera,lidar}'),
        OpaqueFunction(function=_nodes),
    ])
