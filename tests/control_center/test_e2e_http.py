"""End-to-end over real HTTP (#55): uvicorn on a free port, the built UI, replay streaming,
command authorisation and concurrent live ingest. No ROS needed (fake gateway)."""

import json
import socket
import threading
import time

import pytest

uvicorn = pytest.importorskip('uvicorn')
httpx = pytest.importorskip('httpx')
pytest.importorskip('fastapi')

from autocobots_backend.app import create_app  # noqa: E402
from autocobots_backend.db import Store  # noqa: E402

from test_backend import FakeGateway, make_run  # noqa: E402

TOKEN = 'e2e-token'
AUTH = {'Authorization': f'Bearer {TOKEN}'}


def free_port() -> int:
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


@pytest.fixture
def server(tmp_path):
    root = tmp_path / 'results'
    make_run(str(root))
    ui = tmp_path / 'dist'
    (ui / 'assets').mkdir(parents=True)
    (ui / 'index.html').write_text('<!doctype html><div id="root"></div>'
                                   '<script src="/assets/app.js"></script>')
    (ui / 'assets' / 'app.js').write_text('console.log("ui")')
    store = Store(str(tmp_path / 'cc.db'))       # a real file: WAL mode, two threads
    gw = FakeGateway()
    gw.live_run_id = store.get_or_create_run('live/e2e', 'live')
    app = create_app(store, str(root), gw, token=TOKEN, frontend_dir=str(ui))
    port = free_port()
    srv = uvicorn.Server(uvicorn.Config(app, host='127.0.0.1', port=port, log_level='warning'))
    th = threading.Thread(target=srv.run, daemon=True)
    th.start()
    base = f'http://127.0.0.1:{port}'
    for _ in range(100):
        try:
            if httpx.get(base + '/api/health', timeout=0.5).status_code == 200:
                break
        except httpx.HTTPError:
            time.sleep(0.05)
    else:
        pytest.fail('server did not start')
    yield base, store, gw
    srv.should_exit = True
    th.join(5)


def test_ui_and_api_on_one_port(server):
    base, _, _ = server
    r = httpx.get(base + '/')
    assert r.status_code == 200 and 'id="root"' in r.text
    assert httpx.get(base + '/assets/app.js').status_code == 200
    assert httpx.get(base + '/docs').status_code == 200
    assert httpx.get(base + '/api/health').json()['ros'] is True


def test_dashboard_flow(server):
    """What the UI does: import, list, open a replay, read incidents, press the e-stop."""
    base, _, gw = server
    assert httpx.post(base + '/api/runs/import').status_code == 401
    imported = httpx.post(base + '/api/runs/import', headers=AUTH).json()['imported']
    assert len(imported) == 1
    runs = httpx.get(base + '/api/runs?kind=nav_smoke').json()
    rid = runs[0]['id']
    with httpx.stream('GET', f'{base}/api/runs/{rid}/replay') as r:
        assert r.headers['content-type'].startswith('application/x-ndjson')
        events = [json.loads(line) for line in r.iter_lines() if line]
    assert [e['t'] for e in events] == sorted(e['t'] for e in events)
    assert {e['type'] for e in events} == {'pose', 'humans', 'explanation'}
    inc = httpx.get(f'{base}/api/incidents?run_id={rid}').json()
    assert [i['reason_code'] for i in inc] == ['YIELD_TO_CHILD', 'HUMAN_NEARBY']
    assert httpx.post(base + '/api/estop', json={'pressed': True}).json()['ok']
    assert httpx.post(base + '/api/estop', json={'pressed': False}).status_code == 401
    assert httpx.post(base + '/api/estop', json={'pressed': False}, headers=AUTH).status_code == 200
    assert gw.calls == [('estop', True), ('estop', False)]
    log = httpx.get(base + '/api/commands', headers=AUTH).json()
    assert [(c['command'], c['argument'], c['ok']) for c in log] == [
        ('estop', 'release', 1), ('estop', 'press', 1)]


def test_replay_is_paced(server):
    base, _, _ = server
    httpx.post(base + '/api/runs/import', headers=AUTH)
    rid = httpx.get(base + '/api/runs?kind=nav_smoke').json()[0]['id']
    t0 = time.monotonic()
    r = httpx.get(f'{base}/api/runs/{rid}/replay?kinds=pose&speed=10', timeout=10)
    elapsed = time.monotonic() - t0
    assert len(r.text.splitlines()) == 5          # 4 s of poses at 10x -> about 0.4 s
    assert 0.3 < elapsed < 3.0


def test_live_ingest_while_reading(server):
    """The ROS thread writes explanations while the API serves reads (WAL, one lock)."""
    base, store, gw = server
    errors = []

    def writer():
        try:
            for i in range(200):
                store.add_explanation(gw.live_run_id, float(i), 1 + i % 4, 'E2E', 0.3, 0.5, 'x', [i])
                store.add_risk(gw.live_run_id, float(i), i % 5, 0.1)
        except Exception as e:  # noqa: BLE001
            errors.append(e)

    th = threading.Thread(target=writer)
    th.start()
    while th.is_alive():
        assert httpx.get(f'{base}/api/incidents?run_id={gw.live_run_id}&limit=5').status_code == 200
    th.join()
    assert not errors
    assert len(httpx.get(f'{base}/api/runs/{gw.live_run_id}/explanations').json()) == 200
    summary = httpx.get(base + '/api/incidents/summary').json()
    assert sum(s['n'] for s in summary if s['reason_code'] == 'E2E') == 200
