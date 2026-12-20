"""Milestone-1 demonstration: Gazebo warehouse + AMR + LiDAR + SLAM Toolbox + RViz2.

  ros2 launch autocobots_runner mapping_demo.launch.py              # GUI, drive with teleop
  ros2 launch autocobots_runner mapping_demo.launch.py drive:=true  # GUI, scripted route
  ros2 launch autocobots_runner mapping_demo.launch.py headless:=true rviz:=false drive:=true
  ros2 launch autocobots_runner mapping_demo.launch.py scenario:=crossing_person
  ros2 launch autocobots_runner mapping_demo.launch.py drive:=true record_bag:=true   # rosbag2 (#57)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from autocobots_dataset.bag_launch import bag_launch_arguments, record_bag_actions


def generate_launch_description():
    scenarios_share = get_package_share_directory('autocobots_scenarios')
    slam_share = get_package_share_directory('autocobots_slam')
    runner_share = get_package_share_directory('autocobots_runner')

    headless = LaunchConfiguration('headless')
    rviz = LaunchConfiguration('rviz')
    drive = LaunchConfiguration('drive')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(scenarios_share, 'launch', 'scenario_sim.launch.py')),
        launch_arguments={'headless': headless, 'world': LaunchConfiguration('world'),
                          'scenario': LaunchConfiguration('scenario')}.items(),
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_share, 'launch', 'dynamic_slam.launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'slam_mode': LaunchConfiguration('slam_mode'),
            'localizer': 'slam_mapping',
            'enable_ekf': LaunchConfiguration('enable_ekf'),
        }.items(),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(slam_share, 'rviz', 'mapping.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz),
    )

    driver = Node(
        package='autocobots_runner',
        executable='waypoint_drive',
        name='waypoint_drive',
        output='screen',
        parameters=[{'route_file': LaunchConfiguration('route_file'),
                     'use_sim_time': True}],
        condition=IfCondition(drive),
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo server only (no Gazebo GUI)'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz2'),
        DeclareLaunchArgument('drive', default_value='false',
                              description='Follow the scripted mapping route'),
        DeclareLaunchArgument('world', default_value='warehouse.sdf'),
        DeclareLaunchArgument('scenario', default_value='',
                              description='Dynamic scenario name or YAML path ("" = static)'),
        DeclareLaunchArgument('slam_mode', default_value='baseline',
                              description='SLAM pipeline mode: baseline or dynamic'),
        DeclareLaunchArgument('enable_ekf', default_value='false',
                              description='Enable /imu + /odom EKF fusion via robot_localization'),
        DeclareLaunchArgument('route_file',
                              default_value=os.path.join(runner_share, 'config',
                                                         'mapping_route.yaml')),
        *bag_launch_arguments(),
        OpaqueFunction(function=record_bag_actions,
                       args=['mapping', {'localizer': 'slam_mapping'}]),
        sim,
        # Give Gazebo time to load and the robot to spawn before SLAM starts consuming TF.
        TimerAction(period=5.0, actions=[slam]),
        rviz_node,
        TimerAction(period=8.0, actions=[driver]),
    ])
