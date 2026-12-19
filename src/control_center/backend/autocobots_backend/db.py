"""SQLite store for runs, trajectories, human tracks, safety explanations and risk (#53).

Standard library only (sqlite3). One connection per call site; WAL mode so the ROS ingest
thread can write while the API reads.
"""

from __future__ import annotations

import json
import math
import os
import sqlite3
import threading
import time
from typing import Any, Dict, Iterable, List, Optional, Sequence

SCHEMA = """
CREATE TABLE IF NOT EXISTS runs (
    id            INTEGER PRIMARY KEY AUTOINCREMENT,
    name          TEXT NOT NULL UNIQUE,
    kind          TEXT NOT NULL,          -- nav_smoke | live | ...
    scenario      TEXT,
    localizer     TEXT,
    source_dir    TEXT,
    started_at    REAL,                   -- wall clock, s since epoch
    duration_s    REAL,
    goals_reached INTEGER,
    goals_total   INTEGER,
    summary_json  TEXT,                   -- metrics.json / run_info.json content
    imported_at   REAL NOT NULL
);
CREATE TABLE IF NOT EXISTS trajectory (
    run_id INTEGER NOT NULL REFERENCES runs(id) ON DELETE CASCADE,
    t REAL NOT NULL, x REAL, y REAL, yaw REAL
);
CREATE TABLE IF NOT EXISTS humans (
    run_id INTEGER NOT NULL REFERENCES runs(id) ON DELETE CASCADE,
    t REAL NOT NULL, track_id INTEGER, role INTEGER, x REAL, y REAL, vx REAL, vy REAL
);
CREATE TABLE IF NOT EXISTS explanations (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    run_id INTEGER NOT NULL REFERENCES runs(id) ON DELETE CASCADE,
    t REAL NOT NULL, action INTEGER NOT NULL, reason_code TEXT NOT NULL,
    speed_limit_mps REAL, risk_score REAL, text TEXT, tracks_json TEXT, profile TEXT
);
CREATE TABLE IF NOT EXISTS risk (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    run_id INTEGER NOT NULL REFERENCES runs(id) ON DELETE CASCADE,
    t REAL NOT NULL, level INTEGER, score REAL, min_distance_m REAL, ttc_s REAL,
    dominant_track INTEGER
);
CREATE TABLE IF NOT EXISTS commands (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    t REAL NOT NULL, command TEXT NOT NULL, argument TEXT, ok INTEGER, message TEXT,
    client TEXT
);
CREATE INDEX IF NOT EXISTS idx_traj ON trajectory(run_id, t);
CREATE INDEX IF NOT EXISTS idx_hum ON humans(run_id, t);
CREATE INDEX IF NOT EXISTS idx_expl ON explanations(run_id, t);
CREATE INDEX IF NOT EXISTS idx_expl_code ON explanations(reason_code);
CREATE INDEX IF NOT EXISTS idx_risk ON risk(run_id, t);
"""

ACTION_NAMES = ('CONTINUE', 'SLOW_DOWN', 'YIELD', 'REROUTE', 'STOP', 'EMERGENCY_STOP')


def clean(value: Any) -> Any:
    """JSON-safe copy: NaN / inf -> None (metrics.json contains NaN margins)."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {k: clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean(v) for v in value]
    return value


class Store:
    def __init__(self, path: str):
        self.path = path
        if path != ':memory:':
            os.makedirs(os.path.dirname(os.path.abspath(path)) or '.', exist_ok=True)
        self._lock = threading.RLock()
        self._conn = sqlite3.connect(path, check_same_thread=False)
        self._conn.row_factory = sqlite3.Row
        self._conn.execute('PRAGMA foreign_keys = ON')
        if path != ':memory:':
            self._conn.execute('PRAGMA journal_mode = WAL')
        self._conn.executescript(SCHEMA)
        self._conn.commit()

    # ------------------------------------------------------------ helpers
    def _q(self, sql: str, args: Sequence = ()) -> List[Dict[str, Any]]:
        with self._lock:
            return [dict(r) for r in self._conn.execute(sql, args).fetchall()]

    def _x(self, sql: str, args: Sequence = ()) -> int:
        with self._lock:
            cur = self._conn.execute(sql, args)
            self._conn.commit()
            return cur.lastrowid

    def _many(self, sql: str, rows: Iterable[Sequence]) -> None:
        with self._lock:
            self._conn.executemany(sql, rows)
            self._conn.commit()

    # ------------------------------------------------------------ runs
    def upsert_run(self, name: str, kind: str, **fields) -> int:
        """Create the run, or replace its rows if it exists (re-import is idempotent)."""
        existing = self._q('SELECT id FROM runs WHERE name = ?', (name,))
        if existing:
            run_id = existing[0]['id']
            for table in ('trajectory', 'humans', 'explanations', 'risk'):
                self._x(f'DELETE FROM {table} WHERE run_id = ?', (run_id,))
            self._x('DELETE FROM runs WHERE id = ?', (run_id,))
        summary = fields.pop('summary', None)
        cols = ['name', 'kind', 'imported_at', 'summary_json'] + list(fields)
        vals = [name, kind, time.time(),
                json.dumps(clean(summary)) if summary is not None else None] + list(fields.values())
        return self._x(f'INSERT INTO runs ({", ".join(cols)}) VALUES '
                       f'({", ".join("?" for _ in cols)})', vals)

    def get_or_create_run(self, name: str, kind: str = 'live', **fields) -> int:
        existing = self._q('SELECT id FROM runs WHERE name = ?', (name,))
        if existing:
            return existing[0]['id']
        return self.upsert_run(name, kind, started_at=time.time(), **fields)

    def runs(self, scenario: Optional[str] = None, kind: Optional[str] = None,
             limit: int = 100, offset: int = 0) -> List[Dict[str, Any]]:
        sql = ('SELECT r.id, r.name, r.kind, r.scenario, r.localizer, r.started_at, r.duration_s, '
               'r.goals_reached, r.goals_total, r.imported_at, '
               '(SELECT COUNT(*) FROM explanations e WHERE e.run_id = r.id AND e.action > 0) '
               'AS incidents FROM runs r')
        where, args = [], []
        if scenario:
            where.append('r.scenario = ?')
            args.append(scenario)
        if kind:
            where.append('r.kind = ?')
            args.append(kind)
        if where:
            sql += ' WHERE ' + ' AND '.join(where)
        sql += ' ORDER BY r.started_at DESC, r.id DESC LIMIT ? OFFSET ?'
        return self._q(sql, args + [limit, offset])

    def run(self, run_id: int) -> Optional[Dict[str, Any]]:
        rows = self._q('SELECT * FROM runs WHERE id = ?', (run_id,))
        if not rows:
            return None
        r = rows[0]
        r['summary'] = json.loads(r.pop('summary_json')) if r.get('summary_json') else None
        for table in ('trajectory', 'humans', 'explanations', 'risk'):
            r[f'{table}_count'] = self._q(f'SELECT COUNT(*) AS n FROM {table} WHERE run_id = ?',
                                          (run_id,))[0]['n']
        return r

    def delete_run(self, run_id: int) -> bool:
        if not self._q('SELECT id FROM runs WHERE id = ?', (run_id,)):
            return False
        for table in ('trajectory', 'humans', 'explanations', 'risk'):
            self._x(f'DELETE FROM {table} WHERE run_id = ?', (run_id,))
        self._x('DELETE FROM runs WHERE id = ?', (run_id,))
        return True

    # ------------------------------------------------------------ time series
    def add_trajectory(self, run_id: int, rows: Iterable[Sequence[float]]) -> None:
        self._many('INSERT INTO trajectory (run_id, t, x, y, yaw) VALUES (?, ?, ?, ?, ?)',
                   ((run_id, *r) for r in rows))

    def add_humans(self, run_id: int, rows: Iterable[Sequence]) -> None:
        self._many('INSERT INTO humans (run_id, t, track_id, role, x, y, vx, vy) '
                   'VALUES (?, ?, ?, ?, ?, ?, ?, ?)', ((run_id, *r) for r in rows))

    def add_explanation(self, run_id: int, t: float, action: int, reason_code: str,
                        speed_limit_mps: Optional[float] = None, risk_score: Optional[float] = None,
                        text: str = '', tracks: Sequence[int] = (), profile: str = '') -> int:
        if not 0 <= int(action) < len(ACTION_NAMES):
            raise ValueError(f'action must be 0..{len(ACTION_NAMES) - 1}')
        return self._x('INSERT INTO explanations (run_id, t, action, reason_code, speed_limit_mps, '
                       'risk_score, text, tracks_json, profile) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)',
                       (run_id, t, int(action), reason_code, speed_limit_mps, risk_score, text,
                        json.dumps([int(x) for x in tracks]), profile))

    def add_risk(self, run_id: int, t: float, level: int, score: float,
                 min_distance_m: Optional[float] = None, ttc_s: Optional[float] = None,
                 dominant_track: Optional[int] = None) -> int:
        return self._x('INSERT INTO risk (run_id, t, level, score, min_distance_m, ttc_s, '
                       'dominant_track) VALUES (?, ?, ?, ?, ?, ?, ?)',
                       (run_id, t, int(level), float(score), min_distance_m, ttc_s,
                        dominant_track))

    def series(self, table: str, run_id: int, t0: Optional[float] = None,
               t1: Optional[float] = None) -> List[Dict[str, Any]]:
        if table not in ('trajectory', 'humans', 'explanations', 'risk'):
            raise ValueError(table)
        sql, args = f'SELECT * FROM {table} WHERE run_id = ?', [run_id]
        if t0 is not None:
            sql += ' AND t >= ?'
            args.append(t0)
        if t1 is not None:
            sql += ' AND t <= ?'
            args.append(t1)
        rows = self._q(sql + ' ORDER BY t', args)
        for r in rows:
            r.pop('run_id', None)
            if table == 'explanations':
                r['tracks'] = json.loads(r.pop('tracks_json') or '[]')
                r['action_name'] = ACTION_NAMES[r['action']]
        return rows

    def incidents(self, run_id: Optional[int] = None, reason_code: Optional[str] = None,
                  min_action: int = 1, limit: int = 200, offset: int = 0) -> List[Dict[str, Any]]:
        sql = ('SELECT e.*, r.name AS run_name, r.scenario FROM explanations e '
               'JOIN runs r ON r.id = e.run_id WHERE e.action >= ?')
        args: List[Any] = [min_action]
        if run_id is not None:
            sql += ' AND e.run_id = ?'
            args.append(run_id)
        if reason_code:
            sql += ' AND e.reason_code = ?'
            args.append(reason_code)
        rows = self._q(sql + ' ORDER BY r.id DESC, e.t LIMIT ? OFFSET ?', args + [limit, offset])
        for r in rows:
            r['tracks'] = json.loads(r.pop('tracks_json') or '[]')
            r['action_name'] = ACTION_NAMES[r['action']]
        return rows

    def incident_counts(self) -> List[Dict[str, Any]]:
        return self._q('SELECT reason_code, action, COUNT(*) AS n FROM explanations '
                       'WHERE action > 0 GROUP BY reason_code, action ORDER BY n DESC')

    # ------------------------------------------------------------ operator commands (audit)
    def log_command(self, command: str, argument: str, ok: bool, message: str,
                    client: str = '') -> int:
        return self._x('INSERT INTO commands (t, command, argument, ok, message, client) '
                       'VALUES (?, ?, ?, ?, ?, ?)',
                       (time.time(), command, argument, int(bool(ok)), message, client))

    def commands(self, limit: int = 100) -> List[Dict[str, Any]]:
        return self._q('SELECT * FROM commands ORDER BY id DESC LIMIT ?', (limit,))
