"""FastAPI application of the Control Center backend (#53). OpenAPI docs at /docs.

Security model (see doc/api/README.md):
  * binds to 127.0.0.1 by default (__main__.py);
  * read endpoints are open on that interface;
  * every command and write endpoint needs `Authorization: Bearer <AUTOCOBOTS_API_TOKEN>`;
    without a configured token they are disabled (403);
  * the one exception is *pressing* the e-stop, which never needs a token: stopping the robot
    must not depend on credentials. Releasing it and resetting the latch do.
  * every command is written to the commands audit table.
"""

from __future__ import annotations

import hmac
import os
from typing import List, Optional

from fastapi import Depends, FastAPI, Header, HTTPException, Query, Request
from fastapi.responses import JSONResponse, RedirectResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from . import __version__
from .db import ACTION_NAMES, Store, clean
from .importer import import_all
from .replay import KINDS, ndjson
from .ros_gateway import NullGateway


class ExplanationIn(BaseModel):
    t: float
    action: int = Field(..., ge=0, le=len(ACTION_NAMES) - 1)
    reason_code: str = Field(..., min_length=1, max_length=64)
    speed_limit_mps: Optional[float] = None
    risk_score: Optional[float] = None
    text: str = Field('', max_length=1000)
    tracks: List[int] = []
    profile: str = ''


class RiskIn(BaseModel):
    t: float
    level: int = Field(..., ge=0, le=4)
    score: float = Field(..., ge=0.0, le=1.0)
    min_distance_m: Optional[float] = None
    ttc_s: Optional[float] = None
    dominant_track: Optional[int] = None


class RunIn(BaseModel):
    name: str = Field(..., min_length=1, max_length=200)
    scenario: Optional[str] = None


class ProfileIn(BaseModel):
    profile: str = Field(..., min_length=1, max_length=64)


class EstopIn(BaseModel):
    pressed: bool


DEFAULT_FRONTEND = os.path.normpath(os.path.join(os.path.dirname(__file__), '..', '..',
                                                 'frontend', 'dist'))


def create_app(store: Store, results_root: str = 'data/results', gateway=None,
               token: Optional[str] = None, frontend_dir: Optional[str] = None) -> FastAPI:
    gateway = gateway or NullGateway()
    token = token if token is not None else os.environ.get('AUTOCOBOTS_API_TOKEN', '')
    app = FastAPI(title='AutoCobots Control Center API', version=__version__,
                  description='Runs, telemetry, safety incidents and operator commands '
                              '(issue #53). ROS topics: see doc/api/README.md.')

    def require_token(authorization: str = Header('')) -> None:
        if not token:
            raise HTTPException(403, 'write endpoints are disabled: set AUTOCOBOTS_API_TOKEN')
        scheme, _, given = authorization.partition(' ')
        if scheme.lower() != 'bearer' or not hmac.compare_digest(given.strip(), token):
            raise HTTPException(401, 'missing or wrong bearer token',
                                headers={'WWW-Authenticate': 'Bearer'})

    def client(request: Request) -> str:
        return request.client.host if request.client else ''

    def run_or_404(run_id: int):
        r = store.run(run_id)
        if r is None:
            raise HTTPException(404, f'run {run_id} not found')
        return r

    # ------------------------------------------------------------ status
    @app.get('/api/health', tags=['status'])
    def health():
        return {'ok': True, 'version': __version__, 'ros': gateway.available,
                'live_run_id': gateway.live_run_id, 'writes_enabled': bool(token)}

    # ------------------------------------------------------------ runs
    @app.get('/api/runs', tags=['runs'])
    def list_runs(scenario: Optional[str] = None, kind: Optional[str] = None,
                  limit: int = Query(100, ge=1, le=1000), offset: int = Query(0, ge=0)):
        return store.runs(scenario, kind, limit, offset)

    @app.get('/api/runs/{run_id}', tags=['runs'])
    def get_run(run_id: int):
        return JSONResponse(clean(run_or_404(run_id)))

    @app.post('/api/runs/import', tags=['runs'], dependencies=[Depends(require_token)])
    def import_runs():
        """Import every run directory (with run_info.json) under the results root."""
        if not os.path.isdir(results_root):
            raise HTTPException(404, f'results root {results_root} not found')
        return {'imported': import_all(store, results_root)}

    @app.post('/api/runs', tags=['runs'], status_code=201, dependencies=[Depends(require_token)])
    def create_run(body: RunIn):
        return {'id': store.get_or_create_run(body.name, 'external', scenario=body.scenario)}

    @app.delete('/api/runs/{run_id}', tags=['runs'], dependencies=[Depends(require_token)])
    def delete_run(run_id: int):
        if not store.delete_run(run_id):
            raise HTTPException(404, f'run {run_id} not found')
        return {'deleted': run_id}

    @app.get('/api/runs/{run_id}/replay', tags=['runs'])
    def replay(run_id: int, speed: float = Query(0.0, ge=0.0, le=20.0),
               t0: Optional[float] = None, t1: Optional[float] = None,
               kinds: str = Query(','.join(KINDS))):
        """NDJSON stream of pose / humans / explanation / risk events in time order.
        speed=1 plays in recorded time, 0 returns everything at once."""
        run_or_404(run_id)
        wanted = tuple(k for k in kinds.split(',') if k in KINDS)
        if not wanted:
            raise HTTPException(422, f'kinds must be a subset of {",".join(KINDS)}')
        return StreamingResponse(ndjson(store, run_id, speed=speed, t0=t0, t1=t1, kinds=wanted),
                                 media_type='application/x-ndjson')

    @app.get('/api/runs/{run_id}/risk', tags=['telemetry'])
    def run_risk(run_id: int, t0: Optional[float] = None, t1: Optional[float] = None):
        run_or_404(run_id)
        return JSONResponse(clean(store.series('risk', run_id, t0, t1)))

    @app.get('/api/runs/{run_id}/explanations', tags=['telemetry'])
    def run_explanations(run_id: int, t0: Optional[float] = None, t1: Optional[float] = None):
        run_or_404(run_id)
        return JSONResponse(clean(store.series('explanations', run_id, t0, t1)))

    # ------------------------------------------------------------ telemetry ingest
    @app.post('/api/runs/{run_id}/explanations', tags=['telemetry'], status_code=201,
              dependencies=[Depends(require_token)])
    def add_explanation(run_id: int, body: ExplanationIn):
        run_or_404(run_id)
        return {'id': store.add_explanation(run_id, body.t, body.action, body.reason_code,
                                            body.speed_limit_mps, body.risk_score, body.text,
                                            body.tracks, body.profile)}

    @app.post('/api/runs/{run_id}/risk', tags=['telemetry'], status_code=201,
              dependencies=[Depends(require_token)])
    def add_risk(run_id: int, body: RiskIn):
        run_or_404(run_id)
        return {'id': store.add_risk(run_id, body.t, body.level, body.score, body.min_distance_m,
                                     body.ttc_s, body.dominant_track)}

    # ------------------------------------------------------------ incidents
    @app.get('/api/incidents', tags=['safety'])
    def incidents(run_id: Optional[int] = None, reason_code: Optional[str] = None,
                  min_action: int = Query(1, ge=0, le=len(ACTION_NAMES) - 1),
                  limit: int = Query(200, ge=1, le=5000), offset: int = Query(0, ge=0)):
        """Safety decisions at or above min_action (1 = SLOW_DOWN ... 5 = EMERGENCY_STOP)."""
        return JSONResponse(clean(store.incidents(run_id, reason_code, min_action, limit,
                                                  offset)))

    @app.get('/api/incidents/summary', tags=['safety'])
    def incident_summary():
        return [dict(r, action_name=ACTION_NAMES[r['action']]) for r in store.incident_counts()]

    # ------------------------------------------------------------ operator commands
    @app.post('/api/estop', tags=['commands'])
    def estop(body: EstopIn, request: Request, authorization: str = Header('')):
        """Press (no token needed) or release (token needed) the operator e-stop."""
        if not body.pressed:
            require_token(authorization)
        ok, msg = gateway.estop(body.pressed)
        store.log_command('estop', 'press' if body.pressed else 'release', ok, msg,
                          client(request))
        if not ok:
            raise HTTPException(503, msg)
        return {'ok': ok, 'message': msg}

    @app.post('/api/estop/reset', tags=['commands'], dependencies=[Depends(require_token)])
    def estop_reset(request: Request):
        ok, msg = gateway.reset()
        store.log_command('reset', '', ok, msg, client(request))
        if not gateway.available:
            raise HTTPException(503, msg)
        return {'ok': ok, 'message': msg}

    @app.post('/api/profile', tags=['commands'], dependencies=[Depends(require_token)])
    def set_profile(body: ProfileIn, request: Request):
        ok, msg = gateway.set_profile(body.profile)
        store.log_command('set_profile', body.profile, ok, msg, client(request))
        if not gateway.available:
            raise HTTPException(503, msg)
        return {'ok': ok, 'message': msg}

    @app.get('/api/commands', tags=['commands'], dependencies=[Depends(require_token)])
    def command_log(limit: int = Query(100, ge=1, le=1000)):
        return store.commands(limit)

    # ------------------------------------------------------------ operator UI (#54)
    ui = frontend_dir if frontend_dir is not None else DEFAULT_FRONTEND
    if ui and os.path.isfile(os.path.join(ui, 'index.html')):
        app.mount('/', StaticFiles(directory=ui, html=True), name='ui')
    else:
        @app.get('/', include_in_schema=False)
        def no_ui():
            return RedirectResponse('/docs')

    return app
