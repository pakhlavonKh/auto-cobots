"""Browser end-to-end test of the operator UI (#55): the built UI from
src/control_center/frontend/dist, served by the real backend, driven in headless Chromium.

Optional: skipped unless the UI is built (npm run build), Python Playwright is installed
(pip install playwright && playwright install chromium) or a Chrome/Chromium binary is found.
"""

import os
import shutil
import socket
import threading
import time

import pytest

# No module-level pytest.skip: with the ROS launch_testing plugins loaded it skips the whole
# directory (CI: "no tests collected", exit 5). Missing optional parts mark the tests instead.
try:
    import fastapi  # noqa: F401
    import uvicorn
    from playwright import sync_api
except ImportError as exc:
    uvicorn = sync_api = None
    _MISSING = f'optional dependency missing: {exc.name}'
else:
    _MISSING = ''

if not _MISSING:
    from autocobots_backend.app import DEFAULT_FRONTEND, create_app
    from autocobots_backend.db import Store

    from test_backend import FakeGateway, make_run

    if not os.path.isfile(os.path.join(DEFAULT_FRONTEND, 'index.html')):
        _MISSING = 'operator UI not built (cd src/control_center/frontend && npm run build)'

pytestmark = pytest.mark.skipif(bool(_MISSING), reason=_MISSING or 'n/a')


def launch(p):
    try:
        return p.chromium.launch()
    except Exception:  # noqa: BLE001 - bundled browser not installed
        exe = os.environ.get('CHROME_BIN') or next(
            (shutil.which(b) for b in ('google-chrome', 'chromium', 'chromium-browser')
             if shutil.which(b)), None)
        if not exe:
            pytest.skip('no Chromium for Playwright')
        return p.chromium.launch(executable_path=exe, args=['--no-sandbox'])


@pytest.fixture
def ui(tmp_path):
    make_run(str(tmp_path / 'results'))
    store = Store(str(tmp_path / 'cc.db'))
    gw = FakeGateway()
    app = create_app(store, str(tmp_path / 'results'), gw, token='ui-token')
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        port = s.getsockname()[1]
    srv = uvicorn.Server(uvicorn.Config(app, host='127.0.0.1', port=port, log_level='warning'))
    th = threading.Thread(target=srv.run, daemon=True)
    th.start()
    while not srv.started:
        time.sleep(0.05)
    with sync_api.sync_playwright() as p:
        browser = launch(p)
        page = browser.new_page(viewport={'width': 1280, 'height': 900})
        errors = []
        page.on('pageerror', lambda e: errors.append(str(e)))
        yield page, f'http://127.0.0.1:{port}', gw, errors
        browser.close()
    srv.should_exit = True
    th.join(5)


def test_live_view_and_estop(ui):
    page, base, gw, errors = ui
    page.goto(base + '/')
    page.get_by_role('heading', name='AutoCobots Control Center').wait_for()
    assert page.get_by_text('API ROS').is_visible()
    estop = page.get_by_role('button', name='EMERGENCY STOP')
    estop.click()
    page.get_by_text('E-stop: ok').wait_for()
    assert gw.calls == [('estop', True)]
    # release needs the token
    assert page.get_by_role('button', name='Release e-stop').is_disabled()
    page.get_by_placeholder('AUTOCOBOTS_API_TOKEN').fill('ui-token')
    page.get_by_role('button', name='Release e-stop').click()
    page.get_by_text('Release e-stop: ok').wait_for()
    assert gw.calls[-1] == ('estop', False)
    assert not errors, errors


def test_import_replay_and_incidents(ui):
    page, base, _, errors = ui
    page.goto(base + '/')
    page.get_by_role('button', name='Runs & incidents').click()
    page.get_by_text('No runs yet').wait_for()
    page.get_by_role('button', name='Live').click()
    page.get_by_placeholder('AUTOCOBOTS_API_TOKEN').fill('ui-token')
    page.get_by_role('button', name='Runs & incidents').click()
    page.get_by_role('button', name='Import').click()
    page.get_by_text('Imported 1 run(s)').wait_for()
    page.get_by_text('crossing_person/20261219_120000').click()
    page.get_by_text('Incidents (2)').wait_for()
    slider = page.get_by_label('Replay time')
    t0 = float(slider.input_value())
    page.get_by_role('button', name='Play').click()
    page.wait_for_timeout(1200)
    assert float(slider.input_value()) > t0
    page.get_by_role('button', name='Pause').click()
    page.get_by_role('cell', name='YIELD_TO_CHILD').click()       # jump to the incident
    assert float(slider.input_value()) == pytest.approx(11.5)
    page.locator('.feed').get_by_text('Yielding').wait_for()
    assert page.locator('canvas[aria-label^="Replay"]').is_visible()
    assert not errors, errors
