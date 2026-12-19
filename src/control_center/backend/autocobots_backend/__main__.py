"""Run the Control Center backend.

    python3 -m autocobots_backend                       # http://127.0.0.1:8000/docs
    python3 -m autocobots_backend --ros --import-results
    AUTOCOBOTS_API_TOKEN=... python3 -m autocobots_backend --ros

(PYTHONPATH must contain src/control_center/backend; scripts/control_center.sh sets it.)
"""

from __future__ import annotations

import argparse
import os
import sys


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog='autocobots_backend', description=__doc__.split('\n')[1])
    ap.add_argument('--host', default='127.0.0.1', help='bind address (127.0.0.1 = local only)')
    ap.add_argument('--port', type=int, default=8000)
    ap.add_argument('--db', default=os.path.join('data', 'control_center', 'control_center.db'))
    ap.add_argument('--results', default=os.path.join('data', 'results'))
    ap.add_argument('--import-results', action='store_true',
                    help='import all runs under --results at start-up')
    ap.add_argument('--ros', action='store_true',
                    help='connect to ROS 2: live telemetry ingest and operator commands')
    a = ap.parse_args(argv)

    import uvicorn
    from .app import create_app
    from .db import Store
    from .importer import import_all

    store = Store(a.db)
    if a.import_results and os.path.isdir(a.results):
        n = len(import_all(store, a.results))
        print(f'[autocobots_backend] imported {n} run(s) from {a.results}')
    gateway = None
    if a.ros:
        from .ros_gateway import RosGateway
        gateway = RosGateway(store)
        print(f'[autocobots_backend] ROS 2 connected, live run id {gateway.live_run_id}')
    if not os.environ.get('AUTOCOBOTS_API_TOKEN'):
        print('[autocobots_backend] AUTOCOBOTS_API_TOKEN not set: commands other than '
              'e-stop press are disabled')
    if a.host not in ('127.0.0.1', 'localhost', '::1'):
        print(f'[autocobots_backend] WARNING: listening on {a.host}; anyone on that network '
              'can read telemetry and press the e-stop')
    try:
        uvicorn.run(create_app(store, a.results, gateway), host=a.host, port=a.port)
    finally:
        if gateway is not None:
            gateway.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
