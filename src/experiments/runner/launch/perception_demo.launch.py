"""Integration launch for the Milestone 4 perception chain (issue #34).

    simulation (scenario) -> person_detector (2D) -> person_detector_3d -> person_tracker
                          -> person_role_classifier -> [perception_recorder]

    ros2 launch autocobots_runner perception_demo.launch.py                      # dynamic_warehouse
    ros2 launch autocobots_runner perception_demo.launch.py scenario:=crossing_person \
        output_dir:=data/results/perception_eval/manual record:=true

Topics: /perception/detections_2d, /perception/detections_3d, /perception/tracked_persons,
/perception/classified_persons. With record:=true, perception_recorder writes
<output_dir>/perception.jsonl for evaluate_perception (ground truth is read only there,
ADR-002). The robot stays at its spawn pose; people move according to the scenario.
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Fixes applied on top of the packages' own YAML files.
ROLE_CLASSIFIER_OVERRIDES = {'image_topic': '/camera/color/image_raw'}   # bridged topic name


def _repo_root() -> str:
    env_root = os.environ.get('AUTOCOBOTS_REPO_ROOT', '').strip()
    if env_root and os.path.isdir(env_root):
        return env_root
    cur = os.path.dirname(os.path.realpath(__file__))
    for _ in range(6):
        if os.path.isdir(os.path.join(cur, 'src')) and os.path.isdir(os.path.join(cur, 'data')):
            return cur
        cur = os.path.dirname(cur)
    return os.getcwd()


def _yaml_with(path: str, node: str, overrides: dict) -> str:
    """Copy of a parameter YAML with overrides written into the node's own section.

    A parameter dict in a launch file is a '/**' entry, and ROS 2 applies node-name entries
    after '/**' ones, so a dict cannot override a value the YAML sets for the node.
    """
    import tempfile
    import yaml
    with open(path, encoding='utf-8') as fh:
        data = yaml.safe_load(fh) or {}
    data.setdefault(node, {}).setdefault('ros__parameters', {}).update(overrides)
    fd, out = tempfile.mkstemp(prefix=f'{node}_', suffix='.yaml')
    with os.fdopen(fd, 'w', encoding='utf-8') as fh:
        yaml.safe_dump(data, fh)
    return out


def _share(pkg: str):
    try:
        return get_package_share_directory(pkg)
    except PackageNotFoundError:
        return None


def _flag(context, name: str) -> bool:
    return LaunchConfiguration(name).perform(context).strip().lower() in ('1', 'true', 'yes')


def _setup(context):
    root = _repo_root()
    sim_time = {'use_sim_time': True}
    actions = []

    if _flag(context, 'with_sim'):
        scen = _share('autocobots_scenarios')
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(scen, 'launch', 'scenario_sim.launch.py')),
            launch_arguments={'scenario': LaunchConfiguration('scenario'),
                              'headless': LaunchConfiguration('headless')}.items()))

    perception = []
    det = _share('autocobots_detection')
    perception.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(det, 'launch', 'person_detector_3d.launch.py')),
        launch_arguments={'with_2d': 'true', 'use_sim_time': 'true',
                          'model_path': LaunchConfiguration('model_path')}.items()))

    trk = _share('autocobots_tracking')
    if trk is None:
        actions.append(LogInfo(msg='[perception_demo] autocobots_tracking not built (PR #66): '
                                   'running without tracking and roles'))
    else:
        perception.append(Node(
            package='autocobots_tracking', executable='person_tracker', name='person_tracker',
            output='screen', parameters=[os.path.join(trk, 'config', 'tracker.yaml'), sim_time]))
        typ = _share('autocobots_person_type')
        if typ is None or not _flag(context, 'with_roles'):
            actions.append(LogInfo(msg='[perception_demo] role classifier disabled or not built (PR #67)'))
        else:
            perception.append(Node(
                package='autocobots_person_type', executable='person_role_classifier',
                name='person_role_classifier', output='screen',
                parameters=[_yaml_with(os.path.join(typ, 'config', 'person_type.yaml'),
                                       'person_role_classifier',
                                       dict(ROLE_CLASSIFIER_OVERRIDES,
                                            model_weights_path=os.path.join(
                                                root, 'models', 'exported',
                                                'person_type_v1.json'))),
                            sim_time]))

    if _flag(context, 'record'):
        out = LaunchConfiguration('output_dir').perform(context).strip() or os.path.join(
            root, 'data', 'results', 'perception_eval', 'manual')
        out = os.path.abspath(os.path.expanduser(out))
        perception.append(Node(
            package='autocobots_metrics', executable='perception_recorder',
            name='perception_recorder', output='screen',
            parameters=[sim_time, {'output': os.path.join(out, 'perception.jsonl')}]))

    # give Gazebo and the bridge time to come up before the perception nodes subscribe
    delay = float(LaunchConfiguration('perception_delay').perform(context))
    actions.append(TimerAction(period=delay, actions=perception))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='dynamic_warehouse'),
        DeclareLaunchArgument('with_sim', default_value='true',
                              description='false: perception chain only (sim started elsewhere)'),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('with_roles', default_value='true'),
        DeclareLaunchArgument('record', default_value='false'),
        DeclareLaunchArgument('output_dir', default_value='',
                              description='directory for perception.jsonl (record:=true)'),
        DeclareLaunchArgument('model_path', default_value='',
                              description='2D detector ONNX ("" = models/exported/person_detector.onnx)'),
        DeclareLaunchArgument('perception_delay', default_value='8.0',
                              description='seconds before the perception nodes start'),
        OpaqueFunction(function=_setup),
    ])
