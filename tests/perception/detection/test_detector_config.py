"""Static checks of the detector package: topics, contracts, no ground truth (ADR-002)."""

import ast
import os
import re

import pytest
import yaml

PKG = os.path.join('src', 'perception', 'detection')
CFG = os.path.join(PKG, 'config', 'person_detector.yaml')
NODE = os.path.join(PKG, 'autocobots_detection', 'detector_node.py')
BRIDGE = os.path.join('src', 'simulation', 'worlds', 'config', 'bridge.yaml')
MSG = os.path.join('src', 'interfaces', 'msg', 'PersonDetection2D.msg')


def _read(repo_root, rel):
    with open(os.path.join(repo_root, rel), encoding='utf-8') as f:
        return f.read()


@pytest.fixture
def params(repo_root):
    return yaml.safe_load(_read(repo_root, CFG))['person_detector']['ros__parameters']


def test_inputs_are_bridged_camera_topics(repo_root, params):
    bridged = {e['ros_topic_name']: e for e in yaml.safe_load(_read(repo_root, BRIDGE))}
    assert bridged[params['image_topic']]['ros_type_name'] == 'sensor_msgs/msg/Image'
    assert bridged[params['camera_info_topic']]['ros_type_name'] == 'sensor_msgs/msg/CameraInfo'
    assert params['detections_topic'] == '/perception/detections_2d'


def test_no_ground_truth_in_detector(repo_root, params):
    for key, value in params.items():
        assert '/ground_truth' not in str(value), key
    for root, _, files in os.walk(os.path.join(repo_root, PKG, 'autocobots_detection')):
        for name in files:
            if name.endswith('.py') and name not in ('evaluate.py', 'train.py'):
                tree = ast.parse(open(os.path.join(root, name), encoding='utf-8').read())
                docs = {id(n.body[0].value) for n in ast.walk(tree)
                        if isinstance(n, (ast.Module, ast.FunctionDef, ast.ClassDef)) and n.body
                        and isinstance(n.body[0], ast.Expr)
                        and isinstance(n.body[0].value, ast.Constant)}
                strings = [n.value for n in ast.walk(tree) if isinstance(n, ast.Constant)
                           and isinstance(n.value, str) and id(n) not in docs]
                assert not [v for v in strings if 'ground_truth' in v], name


def test_node_defaults_match_yaml(repo_root, params):
    tree = ast.parse(_read(repo_root, NODE))
    defaults = None
    for node in ast.walk(tree):
        if isinstance(node, ast.Dict) and any(
                isinstance(k, ast.Constant) and k.value == 'image_topic' for k in node.keys):
            defaults = ast.literal_eval(node)
    assert defaults is not None
    assert defaults.keys() == params.keys()
    for k, v in defaults.items():
        assert params[k] == v, k


def test_message_fields_used_by_node_exist(repo_root):
    msg = _read(repo_root, MSG)
    fields = set(re.findall(r'^\S+\s+(\w+)', msg, re.M))
    src = _read(repo_root, NODE)
    for f in ('center_x', 'center_y', 'width', 'height', 'score', 'role_hypotheses'):
        assert f in fields and f'm.{f}' in src


def test_runtime_does_not_import_training_frameworks(repo_root):
    """The ROS node must run with onnxruntime only; torch/ultralytics are offline tools."""
    for name in ('detector_node.py', 'inference.py', 'image_utils.py'):
        tree = ast.parse(_read(repo_root, os.path.join(PKG, 'autocobots_detection', name)))
        mods = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                mods |= {a.name.split('.')[0] for a in node.names}
            elif isinstance(node, ast.ImportFrom) and node.module:
                mods.add(node.module.split('.')[0])
        assert not mods & {'torch', 'ultralytics', 'tensorflow'}, name
