"""Launch the Nav2 navigation stack for the AutoCobots AMR.

The last stage on the velocity path is the deterministic safety layer (issue #47):
controller -> velocity_smoother -> collision_monitor -> safety_layer -> /cmd_vel.

global_costmap_rolling:=true makes the global costmap a robot-centred rolling
window (size from nav2_params.yaml) instead of the size of the received map.
Required while mapping online, where the map does not yet cover the goals.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    pkg_share = get_package_share_directory('autocobots_navigation')
    safety_share = get_package_share_directory('autocobots_safety_layer')
    explain_share = get_package_share_directory('autocobots_explanations')

    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')
    use_respawn = LaunchConfiguration('use_respawn')
    log_level = LaunchConfiguration('log_level')

    lifecycle_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower',
        'velocity_smoother',
        'collision_monitor',
    ]

    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites={
                'autostart': autostart,
                'global_costmap.global_costmap.ros__parameters.rolling_window':
                    LaunchConfiguration('global_costmap_rolling'),
            },
            convert_types=True,
        ),
        allow_substs=True,
    )

    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(pkg_share, 'config', 'nav2_params.yaml'),
            description='Nav2 parameter file',
        ),
        DeclareLaunchArgument(
            'global_costmap_rolling', default_value='false',
            description='Robot-centred rolling global costmap (use while mapping online)',
        ),
        DeclareLaunchArgument(
            'safety_params_file',
            default_value=os.path.join(safety_share, 'config', 'safety_layer.yaml'),
            description='Safety layer parameter file',
        ),
        DeclareLaunchArgument(
            'use_explanations', default_value='true',
            description='Publish /safety/explanations for every safety decision (#49)',
        ),
        DeclareLaunchArgument(
            'use_hold', default_value='false',
            description='Safety layer holds on /navigation/yield (human-aware nav, #48)',
        ),
        DeclareLaunchArgument(
            'use_risk', default_value='false',
            description='Safety layer caps/stops on /safety/risk (needs the risk node, #45)',
        ),
        DeclareLaunchArgument('use_respawn', default_value='false'),
        DeclareLaunchArgument('log_level', default_value='info'),
        GroupAction([
            SetParameter('use_sim_time', use_sim_time),
            Node(
                package='nav2_controller',
                executable='controller_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
            ),
            Node(
                package='nav2_smoother',
                executable='smoother_server',
                name='smoother_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='nav2_planner',
                executable='planner_server',
                name='planner_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='nav2_behaviors',
                executable='behavior_server',
                name='behavior_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
            ),
            Node(
                package='nav2_bt_navigator',
                executable='bt_navigator',
                name='bt_navigator',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='nav2_waypoint_follower',
                executable='waypoint_follower',
                name='waypoint_follower',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='nav2_velocity_smoother',
                executable='velocity_smoother',
                name='velocity_smoother',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
            ),
            Node(
                package='nav2_collision_monitor',
                executable='collision_monitor',
                name='collision_monitor',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            # Not a lifecycle node: it must publish (zero) velocity from the first moment.
            Node(
                package='autocobots_safety_layer',
                executable='safety_layer',
                name='safety_layer',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                # A launch dict is a "/**" override, which loses against the node-name
                # entries of the YAML, so the flags are rewritten into the YAML itself.
                parameters=[ParameterFile(RewrittenYaml(
                    source_file=LaunchConfiguration('safety_params_file'),
                    param_rewrites={'use_risk': LaunchConfiguration('use_risk'),
                                    'use_hold': LaunchConfiguration('use_hold')},
                    convert_types=True), allow_substs=True)],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='autocobots_explanations',
                executable='safety_explanations',
                name='safety_explanations',
                output='screen',
                condition=IfCondition(LaunchConfiguration('use_explanations')),
                parameters=[os.path.join(explain_share, 'config', 'explanations.yaml'),
                            {'use_sim_time': use_sim_time}],
                arguments=['--ros-args', '--log-level', log_level],
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                arguments=['--ros-args', '--log-level', log_level],
                parameters=[{'autostart': autostart}, {'node_names': lifecycle_nodes}],
            ),
        ]),
    ])
