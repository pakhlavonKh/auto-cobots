"""Chronological replay of a stored run as NDJSON events (#53)."""

from __future__ import annotations

import heapq
import json
import time
from typing import Dict, Iterator, List, Optional

from .db import Store, clean

KINDS = ('pose', 'humans', 'explanation', 'risk')


def events(store: Store, run_id: int, t0: Optional[float] = None, t1: Optional[float] = None,
           kinds=KINDS) -> Iterator[Dict]:
    """Merge trajectory, humans (grouped per stamp), explanations and risk by time."""
    streams = []
    if 'pose' in kinds:
        streams.append(({'type': 'pose', 't': r['t'], 'x': r['x'], 'y': r['y'], 'yaw': r['yaw']}
                        for r in store.series('trajectory', run_id, t0, t1)))
    if 'humans' in kinds:
        def humans():
            cur_t, people = None, []
            for r in store.series('humans', run_id, t0, t1):
                if cur_t is not None and r['t'] != cur_t:
                    yield {'type': 'humans', 't': cur_t, 'people': people}
                    people = []
                cur_t = r['t']
                people.append({k: r[k] for k in ('track_id', 'role', 'x', 'y', 'vx', 'vy')})
            if cur_t is not None:
                yield {'type': 'humans', 't': cur_t, 'people': people}
        streams.append(humans())
    if 'explanation' in kinds:
        streams.append(dict(r, type='explanation') for r in store.series('explanations', run_id,
                                                                         t0, t1))
    if 'risk' in kinds:
        streams.append(dict(r, type='risk') for r in store.series('risk', run_id, t0, t1))
    for i, ev in enumerate(heapq.merge(*streams, key=lambda e: e['t'])):
        ev.pop('id', None)
        yield ev


def ndjson(store: Store, run_id: int, speed: float = 0.0, **kw) -> Iterator[bytes]:
    """NDJSON lines; speed > 0 paces them in (run) real time / speed, 0 = as fast as possible."""
    start_wall: Optional[float] = None
    start_t: Optional[float] = None
    for ev in events(store, run_id, **kw):
        if speed > 0.0:
            if start_wall is None:
                start_wall, start_t = time.monotonic(), ev['t']
            delay = (ev['t'] - start_t) / speed - (time.monotonic() - start_wall)
            if delay > 0:
                time.sleep(min(delay, 5.0))
        yield (json.dumps(clean(ev), separators=(',', ':')) + '\n').encode()
