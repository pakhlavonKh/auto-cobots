"""Publish the AutoCobots robot model (robot_state_publisher).

Processes urdf/autocobot.urdf.xacro and publishes /robot_description plus the
static/fixed-joint TFs (base_link -> chassis, laser, casters) and wheel TFs
from /joint_states.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('autocobots_description')

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('robot_params_file')

    robot_description = ParameterValue(
        Command([
            'xacro ',
            PathJoinSubstitution([pkg_share, 'urdf', 'autocobot.urdf.xacro']),
            ' params_file:=', params_file,
        ]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use /clock from the simulator'),
        DeclareLaunchArgument(
            'robot_params_file',
            default_value=PathJoinSubstitution([pkg_share, 'config', 'robot.yaml']),
            description='YAML file with robot geometry and sensor parameters'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': use_sim_time,
            }],
        ),
    ])
