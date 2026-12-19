"""rosbridge WebSocket bridge for the Control Center (issue #52).

    ros2 launch autocobots_bridge bridge.launch.py                 # ws://127.0.0.1:9090
    ros2 launch autocobots_bridge bridge.launch.py address:=0.0.0.0   # LAN, see doc/api

Starts rosbridge_websocket with the allowlists of config/bridge.yaml and rosapi (topic and
service listing for roslibjs). address and port are passed only here, not in the YAML: a
launch dict cannot override a value the YAML sets for the node.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('autocobots_bridge'), 'config', 'bridge.yaml')
    sim_time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                               value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('address', default_value='127.0.0.1',
                              description='Bind address (127.0.0.1 = this machine only)'),
        DeclareLaunchArgument('port', default_value='9090'),
        LogInfo(msg=['[autocobots_bridge] rosbridge on ws://', LaunchConfiguration('address'),
                     ':', LaunchConfiguration('port')]),
        Node(
            package='rosbridge_server', executable='rosbridge_websocket',
            name='rosbridge_websocket', output='screen',
            parameters=[cfg, sim_time,
                        {'address': LaunchConfiguration('address'),
                         'port': ParameterValue(LaunchConfiguration('port'), value_type=int)}],
        ),
        Node(package='rosapi', executable='rosapi_node', name='rosapi', output='screen',
             parameters=[cfg, sim_time]),
    ])
