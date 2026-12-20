"""Control Center backend (#53): store, importer, replay and the REST API (no ROS needed)."""

import csv
import json
import os

import pytest

from autocobots_backend.db import Store, clean
from autocobots_backend.importer import find_run_dirs, import_all
from autocobots_backend.replay import events

TOKEN = 'test-token'
AUTH = {'Authorization': f'Bearer {TOKEN}'}


def make_run(root, name='nav/crossing_person/20261219_120000', scenario='crossing_person'):
    d = os.path.join(root, name)
    os.makedirs(os.path.join(d, 'metrics'))
    with open(os.path.join(d, 'run_info.json'), 'w') as fh:
        json.dump({'scenario': scenario, 'localizer': 'amcl', 'goals_reached': 4,
                   'goals_total': 4}, fh)
    with open(os.path.join(d, 'metrics.json'), 'w') as fh:
        fh.write('{"safety": {"overall": {"min_margin_m": NaN}}}')
    with open(os.path.join(d, 'metrics', 'ground_truth.csv'), 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['timestamp_s', 'x', 'y', 'yaw'])
        for i in range(5):
            w.writerow([10.0 + i, i * 0.5, 0.0, 0.0])
    with open(os.path.join(d, 'metrics', 'humans.csv'), 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['timestamp_s', 'track_id', 'role', 'x', 'y', 'vx', 'vy'])
        for i in range(3):
            w.writerow([10.0 + i, 1, 2, 3.0, 1.0 - i, 0.0, -1.0])
            w.writerow([10.0 + i, 2, 1, 5.0, 2.0, 0.0, 0.0])
    with open(os.path.join(d, 'explanations.jsonl'), 'w') as fh:
        fh.write(json.dumps({'t': 11.5, 'profile': 'default', 'action': 2,
                             'reason_code': 'YIELD_TO_CHILD', 'speed_limit_mps': 0.0,
                             'risk_score': 0.7, 'tracks': [1], 'text': 'Yielding'}) + '\n')
        fh.write(json.dumps({'t': 12.5, 'action': 1, 'reason_code': 'HUMAN_NEARBY',
                             'speed_limit_mps': 0.3, 'risk_score': 0.4, 'tracks': [2],
                             'text': 'Slowing'}) + '\n')
        fh.write('{"t": 13.0, "act')                       # torn last line
    return d


@pytest.fixture
def store():
    return Store(':memory:')


def test_clean_nan():
    assert clean({'a': float('nan'), 'b': [1.0, float('inf')]}) == {'a': None, 'b': [1.0, None]}


def test_import(store, tmp_path):
    make_run(str(tmp_path))
    assert len(find_run_dirs(str(tmp_path))) == 1
    ids = import_all(store, str(tmp_path))
    run = store.run(ids['nav/crossing_person/20261219_120000'])
    assert run['scenario'] == 'crossing_person' and run['goals_reached'] == 4
    assert run['duration_s'] == pytest.approx(4.0)
    assert run['trajectory_count'] == 5 and run['humans_count'] == 6
    assert run['explanations_count'] == 2
    assert run['summary']['metrics']['safety']['overall']['min_margin_m'] is None


def test_reimport_is_idempotent(store, tmp_path):
    make_run(str(tmp_path))
    import_all(store, str(tmp_path))
    import_all(store, str(tmp_path))
    assert len(store.runs()) == 1
    assert store.run(store.runs()[0]['id'])['trajectory_count'] == 5


def test_incidents_and_counts(store, tmp_path):
    make_run(str(tmp_path))
    import_all(store, str(tmp_path))
    inc = store.incidents()
    assert [i['reason_code'] for i in inc] == ['YIELD_TO_CHILD', 'HUMAN_NEARBY']
    assert inc[0]['action_name'] == 'YIELD' and inc[0]['tracks'] == [1]
    assert [i['reason_code'] for i in store.incidents(min_action=2)] == ['YIELD_TO_CHILD']
    assert store.runs()[0]['incidents'] == 2


def test_replay_order(store, tmp_path):
    make_run(str(tmp_path))
    run_id = list(import_all(store, str(tmp_path)).values())[0]
    evs = list(events(store, run_id))
    ts = [e['t'] for e in evs]
    assert ts == sorted(ts)
    kinds = {e['type'] for e in evs}
    assert kinds == {'pose', 'humans', 'explanation'}
    humans = [e for e in evs if e['type'] == 'humans']
    assert len(humans) == 3 and len(humans[0]['people']) == 2
    window = list(events(store, run_id, t0=11.0, t1=12.0, kinds=('pose',)))
    assert [e['t'] for e in window] == [11.0, 12.0]


def test_bad_action_rejected(store):
    rid = store.get_or_create_run('x')
    with pytest.raises(ValueError):
        store.add_explanation(rid, 0.0, 9, 'X')


# ---------------------------------------------------------------- API
fastapi = pytest.importorskip('fastapi')
pytest.importorskip('httpx')
from fastapi.testclient import TestClient  # noqa: E402

from autocobots_backend.app import create_app  # noqa: E402


class FakeGateway:
    available = True
    live_run_id = None

    def __init__(self):
        self.calls = []

    def estop(self, pressed):
        self.calls.append(('estop', pressed))
        return True, 'ok'

    def reset(self):
        self.calls.append(('reset',))
        return True, 'reset'

    def set_profile(self, name):
        self.calls.append(('profile', name))
        return name in ('default', 'hospital'), 'unknown profile' if name == 'x' else 'set'


@pytest.fixture
def api(store, tmp_path):
    make_run(str(tmp_path))
    gw = FakeGateway()
    return TestClient(create_app(store, str(tmp_path), gw, token=TOKEN)), gw, store


def test_health(api):
    c, _, _ = api
    r = c.get('/api/health').json()
    assert r['ok'] and r['ros'] and r['writes_enabled']


def test_import_needs_token(api):
    c, _, _ = api
    assert c.post('/api/runs/import').status_code == 401
    assert c.post('/api/runs/import', headers={'Authorization': 'Bearer nope'}).status_code == 401
    r = c.post('/api/runs/import', headers=AUTH)
    assert r.status_code == 200 and len(r.json()['imported']) == 1


def test_runs_and_details(api):
    c, _, _ = api
    c.post('/api/runs/import', headers=AUTH)
    runs = c.get('/api/runs').json()
    assert len(runs) == 1 and runs[0]['scenario'] == 'crossing_person'
    rid = runs[0]['id']
    assert c.get(f'/api/runs/{rid}').json()['summary']['metrics']['safety']['overall'][
        'min_margin_m'] is None
    assert c.get('/api/runs/999').status_code == 404
    assert c.get('/api/runs?scenario=dynamic_warehouse').json() == []


def test_replay_stream(api):
    c, _, _ = api
    c.post('/api/runs/import', headers=AUTH)
    rid = c.get('/api/runs').json()[0]['id']
    r = c.get(f'/api/runs/{rid}/replay?kinds=pose,explanation')
    assert r.headers['content-type'].startswith('application/x-ndjson')
    lines = [json.loads(x) for x in r.text.splitlines()]
    assert len(lines) == 7 and {x['type'] for x in lines} == {'pose', 'explanation'}
    assert c.get(f'/api/runs/{rid}/replay?kinds=bogus').status_code == 422


def test_incidents_api(api):
    c, _, _ = api
    c.post('/api/runs/import', headers=AUTH)
    assert len(c.get('/api/incidents').json()) == 2
    assert len(c.get('/api/incidents?reason_code=YIELD_TO_CHILD').json()) == 1
    summary = c.get('/api/incidents/summary').json()
    assert {s['reason_code'] for s in summary} == {'YIELD_TO_CHILD', 'HUMAN_NEARBY'}


def test_telemetry_ingest(api):
    c, _, _ = api
    rid = c.post('/api/runs', json={'name': 'ext/1'}, headers=AUTH).json()['id']
    body = {'t': 1.0, 'action': 4, 'reason_code': 'PERSON_TOO_CLOSE', 'text': 'Stop'}
    assert c.post(f'/api/runs/{rid}/explanations', json=body).status_code == 401
    assert c.post(f'/api/runs/{rid}/explanations', json=body, headers=AUTH).status_code == 201
    assert c.post(f'/api/runs/{rid}/explanations', json=dict(body, action=7),
                  headers=AUTH).status_code == 422
    assert c.post(f'/api/runs/{rid}/risk', json={'t': 1.0, 'level': 3, 'score': 0.8},
                  headers=AUTH).status_code == 201
    assert c.get(f'/api/runs/{rid}/risk').json()[0]['level'] == 3
    assert c.get(f'/api/runs/{rid}/explanations').json()[0]['action_name'] == 'STOP'
    assert c.delete(f'/api/runs/{rid}', headers=AUTH).status_code == 200
    assert c.get(f'/api/runs/{rid}').status_code == 404


def test_estop_press_needs_no_token_release_does(api):
    c, gw, store = api
    assert c.post('/api/estop', json={'pressed': True}).status_code == 200
    assert c.post('/api/estop', json={'pressed': False}).status_code == 401
    assert c.post('/api/estop', json={'pressed': False}, headers=AUTH).status_code == 200
    assert c.post('/api/estop/reset').status_code == 401
    assert c.post('/api/estop/reset', headers=AUTH).json()['ok']
    assert gw.calls == [('estop', True), ('estop', False), ('reset',)]
    log = c.get('/api/commands', headers=AUTH).json()
    assert [x['argument'] for x in log if x['command'] == 'estop'] == ['release', 'press']


def test_profile(api):
    c, gw, _ = api
    assert c.post('/api/profile', json={'profile': 'hospital'}).status_code == 401
    assert c.post('/api/profile', json={'profile': 'hospital'}, headers=AUTH).json()['ok']
    r = c.post('/api/profile', json={'profile': 'x'}, headers=AUTH).json()
    assert not r['ok'] and r['message'] == 'unknown profile'


def test_writes_disabled_without_token(store, tmp_path):
    c = TestClient(create_app(store, str(tmp_path), FakeGateway(), token=''))
    assert c.post('/api/runs/import', headers=AUTH).status_code == 403
    assert c.post('/api/estop', json={'pressed': True}).status_code == 200   # still allowed
    assert not c.get('/api/health').json()['writes_enabled']


def test_no_ros(store, tmp_path):
    c = TestClient(create_app(store, str(tmp_path), None, token=TOKEN))
    assert not c.get('/api/health').json()['ros']
    assert c.post('/api/estop', json={'pressed': True}).status_code == 503
    assert c.post('/api/profile', json={'profile': 'default'}, headers=AUTH).status_code == 503
    assert len(c.get('/api/commands', headers=AUTH).json()) == 2     # failures are audited


def test_openapi(api):
    c, _, _ = api
    paths = c.get('/openapi.json').json()['paths']
    for p in ('/api/runs', '/api/runs/{run_id}/replay', '/api/incidents', '/api/estop',
              '/api/profile'):
        assert p in paths


def test_gateway_uses_real_message_fields(repo_root):
    """ros_gateway.py cannot run without ROS here: check its field names against the .msg files."""
    import re
    src = open(os.path.join(repo_root, 'src', 'control_center', 'backend', 'autocobots_backend',
                            'ros_gateway.py'), encoding='utf-8').read()
    fields = set()
    for name in ('RiskAssessment', 'SafetyExplanation'):
        path = os.path.join(repo_root, 'src', 'interfaces', 'msg',
                            f'{name}.msg')
        for line in open(path, encoding='utf-8'):
            parts = line.split('#')[0].split()
            if len(parts) == 2:
                fields.add(parts[1])
    used = set(re.findall(r'\bm\.([a-z_]+)', src))
    assert used and used <= fields, used - fields
    assert "'/safety/estop'" in src and "'/safety/reset'" in src
    assert "'/safety/set_behavior_profile'" in src


def test_serves_built_ui(store, tmp_path):
    ui = tmp_path / 'dist'
    ui.mkdir()
    (ui / 'index.html').write_text('<div id="root"></div>')
    c = TestClient(create_app(store, str(tmp_path), None, token=TOKEN, frontend_dir=str(ui)))
    assert 'id="root"' in c.get('/').text
    assert c.get('/api/health').json()['ok']          # API routes still win over the UI mount


def test_redirects_to_docs_without_ui(store, tmp_path):
    c = TestClient(create_app(store, str(tmp_path), None, token=TOKEN, frontend_dir=''))
    r = c.get('/', follow_redirects=False)
    assert r.status_code in (302, 307) and r.headers['location'] == '/docs'
