"""Gazebo warehouse simulation with an optional dynamic scenario.

  ros2 launch autocobots_scenarios scenario_sim.launch.py                       # static world
  ros2 launch autocobots_scenarios scenario_sim.launch.py scenario:=fallen_box
  ros2 launch autocobots_scenarios scenario_sim.launch.py scenario:=/abs/path/my_scenario.yaml

Launch arguments:
  world        base world (file name in share/autocobots_gazebo/worlds or absolute path)
  scenario     scenario name (share/autocobots_scenarios/scenarios/<name>.yaml), absolute
               YAML path, or empty / "none" for the static baseline
  headless     forwarded to autocobots_gazebo/sim.launch.py
  events_dir   if set, scenario_events also writes <events_dir>/events.csv

With a scenario, the world is generated (base world + mannequins + parked props)
into $TMPDIR/autocobots/, then avatar_driver and scenario_events are started.
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    from autocobots_scenarios.scenario import load_scenario
    from autocobots_scenarios.world_builder import resolve_base_world, write_world

    gazebo_share = get_package_share_directory('autocobots_gazebo')
    scenario_arg = LaunchConfiguration('scenario').perform(context).strip()
    world_arg = LaunchConfiguration('world').perform(context).strip()
    headless = LaunchConfiguration('headless').perform(context)
    events_dir = LaunchConfiguration('events_dir').perform(context).strip()

    sim_args = {'headless': headless}
    actions = []
    if scenario_arg.lower() in ('', 'none'):
        sim_args['world'] = world_arg
        actions.append(LogInfo(msg='[autocobots_scenarios] no scenario: static world'))
    else:
        scenario = load_scenario(scenario_arg)
        base_world = resolve_base_world(world_arg or scenario.world)
        out_dir = os.path.join(tempfile.gettempdir(), 'autocobots')
        stem = os.path.splitext(os.path.basename(base_world))[0]
        world_file = write_world(scenario, base_world,
                                 os.path.join(out_dir, f'{stem}__{scenario.name}.sdf'))
        sim_args['world'] = world_file
        actions.append(LogInfo(
            msg=f'[autocobots_scenarios] scenario={scenario.name} ({scenario.source}) '
                f'world={world_file}'))
        common = {'scenario_file': scenario.source, 'use_sim_time': True}
        actions.append(TimerAction(period=3.0, actions=[
            Node(package='autocobots_human_avatars', executable='avatar_driver',
                 name='avatar_driver', output='screen', parameters=[common]),
            Node(package='autocobots_scenarios', executable='scenario_events',
                 name='scenario_events', output='screen',
                 parameters=[dict(common, world_file=base_world, output_dir=events_dir)]),
        ]))

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_share, 'launch', 'sim.launch.py')),
        launch_arguments=sim_args.items(),
    )
    return [sim] + actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='warehouse.sdf'),
        DeclareLaunchArgument('scenario', default_value='',
                              description='Scenario name or YAML path ("" = static world)'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('events_dir', default_value='',
                              description='Directory for events.csv (optional)'),
        OpaqueFunction(function=_setup),
    ])
