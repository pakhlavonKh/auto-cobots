# Operator Control Center UI (issue #54)

React + roslibjs dashboard for the AutoCobots cobot. See `doc/api/README.md` for the
rosbridge topics and REST endpoints it uses.

| View | Content | Source |
|---|---|---|
| **Live** | map, robot pose (TF `map → base_link`), people coloured by role with velocity, predicted trajectories, global plan; safety state, profile, speed limit, human-aware navigation state, collision risk, people list, decision feed | rosbridge `ws://<host>:9090` |
| **Live: operator controls** | e-stop (no token), release / reset / behaviour profile (token) | REST `POST /api/estop`, `/api/estop/reset`, `/api/profile` |
| **Runs & incidents** | recorded runs, time-scrubbable replay of robot + people + decisions, incident table (click to jump) | REST `/api/runs`, `/api/runs/{id}/replay`, `/api/incidents` |

The browser never publishes to rosbridge: every command goes through the REST API, so it
is authenticated (except pressing the e-stop) and written to the audit log. The API token is
kept in `sessionStorage` only, and is gone when the tab closes.

![Live view](../../../doc/api/images/control-center-live.png)
![Runs and incidents](../../../doc/api/images/control-center-runs.png)

(Screenshots taken with a synthetic rosbridge feed and a synthetic recorded run.)

## Run

Needs Node.js 18 or newer (`sudo apt install nodejs npm` on Ubuntu 24.04).

```bash
cd src/control_center/frontend
npm ci              # once
npm run build       # dist/ is served by the backend at http://127.0.0.1:8000/
npm test            # unit + component tests (vitest, jsdom)
npm run dev         # live-reload dev server at http://127.0.0.1:5173 (/api -> :8000)
```

Or simply run `scripts/control_center.sh` from the repository root. It builds the UI on the first start, then launches the bridge and the backend.

The rosbridge URL, the fixed frame (`map`) and the robot frame (`base_link`) can be changed in the Live view, and the UI remembers them. Use `odom` as the fixed frame when no localisation is running.
