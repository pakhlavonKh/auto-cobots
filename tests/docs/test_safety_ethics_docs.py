"""Safety, ethics and privacy documentation stays true to the code (#59).

* every `path::test` and source path in the traceability matrix exists;
* every test named in the safety & ethics documents exists somewhere under tests/;
* the numbers the documents rely on still match the configuration.
"""

import ast
import os
import re

import pytest
import yaml

DOC = os.path.join('doc', 'safety-and-ethics')
MATRIX = os.path.join(DOC, 'traceability-matrix.md')
DOCS = ['README.md', 'safety-case.md', 'bias-and-misclassification.md', 'privacy.md',
        'security.md', 'traceability-matrix.md']
STANDARDS = ['README.md', 'iso-10218.md', 'iso-ts-15066.md', 'iso-3691-4.md', 'related.md']
PROFILES = os.path.join('src', 'safety_control', 'behavior_profiles', 'config',
                        'behavior_profiles.yaml')


def read(repo_root, *parts):
    with open(os.path.join(repo_root, *parts), encoding='utf-8') as f:
        return f.read()


def test_functions(repo_root, path):
    tree = ast.parse(read(repo_root, path))
    return {n.name for n in ast.walk(tree)
            if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef)) and n.name.startswith('test_')}


test_functions.__test__ = False   # helper, not a test


@pytest.fixture(scope='module')
def all_tests(repo_root):
    names = set()
    for root, _, files in os.walk(os.path.join(repo_root, 'tests')):
        for f in files:
            if f.startswith('test_') and f.endswith('.py'):
                names |= test_functions(repo_root, os.path.relpath(os.path.join(root, f),
                                                                   repo_root))
    return names


def test_documents_exist(repo_root):
    for d in DOCS:
        assert os.path.isfile(os.path.join(repo_root, DOC, d)), d
    for s in STANDARDS:
        assert os.path.isfile(os.path.join(repo_root, 'ref', 'standards', s)), s


def test_matrix_references_exist(repo_root):
    text = read(repo_root, MATRIX)
    refs = re.findall(r'`(tests/[\w/.-]+\.py)::(test_\w+)`', text)
    assert len(refs) >= 40, 'the matrix should reference the verifying tests'
    missing = [f'{p}::{t}' for p, t in refs
               if not os.path.isfile(os.path.join(repo_root, p))
               or t not in test_functions(repo_root, p)]
    assert not missing, f'traceability matrix references missing tests: {missing}'


def test_matrix_source_paths_exist(repo_root):
    text = read(repo_root, MATRIX)
    paths = set(re.findall(r'`((?:src|scripts)/[\w/.-]+)`', text))
    assert paths
    missing = [p for p in paths if not os.path.exists(os.path.join(repo_root, p))]
    assert not missing, f'traceability matrix names missing files: {missing}'


def test_every_matrix_row_has_a_status_and_a_test(repo_root):
    rows = [ln for ln in read(repo_root, MATRIX).splitlines()
            if re.match(r'\| [TPS]\d+ \|', ln)]
    assert len(rows) >= 18
    for row in rows:
        assert '::test_' in row, row.split('|')[1]
        assert any(s in row for s in ('✓', '◐', '✗')), row.split('|')[1]


def test_tests_named_in_documents_exist(repo_root, all_tests):
    named = set()
    for d in DOCS:
        named |= set(re.findall(r'`(test_\w+)`', read(repo_root, DOC, d)))
    assert named
    assert not named - all_tests, f'documents name tests that do not exist: {named - all_tests}'


def test_relative_links_resolve(repo_root):
    for folder, docs in ((DOC, DOCS), (os.path.join('ref', 'standards'), STANDARDS)):
        for d in docs:
            for link in re.findall(r'\]\(([^)#:]+)(?:#[^)]*)?\)', read(repo_root, folder, d)):
                target = os.path.normpath(os.path.join(repo_root, folder, link))
                assert os.path.exists(target), f'{folder}/{d}: broken link {link}'


# ---------------------------------------------------------------- facts the documents rely on
@pytest.fixture(scope='module')
def profiles(repo_root):
    return yaml.safe_load(read(repo_root, PROFILES))['profiles']


def test_unknown_margin_is_the_widest(profiles):
    """Conservative fallback: UNKNOWN keeps the widest margin and reaction distance."""
    for name, p in profiles.items():
        roles = p['roles']
        unknown = roles['unknown']
        for role, rule in roles.items():
            assert unknown['safety_margin_m'] >= rule['safety_margin_m'], (name, role)
            assert unknown['reaction_distance_m'] >= rule['reaction_distance_m'], (name, role)


def test_finding_f1_is_documented_while_it_exists(repo_root, profiles):
    """F1: UNKNOWN may drive faster than child. Once fixed, update the documents and this test."""
    gap = [name for name, p in profiles.items()
           if p['roles']['unknown']['max_speed_mps'] > min(r['max_speed_mps']
                                                          for r in p['roles'].values())]
    readme = read(repo_root, DOC, 'README.md')
    if gap:
        assert '| F1 |' in readme and all(g in readme for g in ('default', 'cautious'))
    assert sorted(gap) == ['cautious', 'default'], \
        f'F1 changed ({gap}): update doc/safety-and-ethics (README, bias, matrix T10)'


def test_default_numbers_in_bias_doc(repo_root, profiles):
    text = read(repo_root, DOC, 'bias-and-misclassification.md')
    for role in ('worker', 'visitor', 'child', 'unknown'):
        r = profiles['default']['roles'][role]
        row = next(ln for ln in text.splitlines()
                   if ln.lower().startswith(f'| {role}') or ln.startswith(f'| **{role.upper()}**'))
        assert f"{r['safety_margin_m']:.2f} m" in row, role
        assert f"{r['max_speed_mps']:.2f} m/s" in row, role


def test_classifier_threshold_in_docs(repo_root):
    cfg = yaml.safe_load(read(repo_root, 'src', 'perception', 'person_type', 'config',
                              'person_type.yaml'))['person_role_classifier']['ros__parameters']
    text = read(repo_root, DOC, 'bias-and-misclassification.md')
    assert f"**{cfg['confidence_threshold']:.2f}**" in text
    assert f"α = {cfg['temporal_ema_alpha']}" in text
    assert f"penalty {cfg['occlusion_confidence_penalty']}" in text


def test_light_bag_profile_has_no_images(repo_root):
    from autocobots_dataset.bag_topics import topics_for
    light = topics_for('light')
    assert not any('image' in t for t in light)
    assert any('image' in t for t in topics_for('full'))
    launch = read(repo_root, 'src', 'experiments', 'logging', 'autocobots_dataset',
                  'bag_launch.py')
    assert "DeclareLaunchArgument('bag_profile', default_value='light'" in launch


def test_safety_layer_numbers_in_docs(repo_root):
    cfg = yaml.safe_load(read(repo_root, 'src', 'safety_control', 'safety_layer', 'config',
                              'safety_layer.yaml'))['safety_layer']['ros__parameters']
    matrix = read(repo_root, MATRIX)
    assert f"{cfg['max_linear_speed']} m/s" in matrix
    assert f"{cfg['max_angular_speed']} rad/s" in matrix
