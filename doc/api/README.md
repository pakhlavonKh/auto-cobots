# Control Center API (issues #52, #53)

The Control Center talks to the robot in two ways:

| Interface | Port | Used for | Package |
|---|---|---|---|
| rosbridge WebSocket (roslibjs) | 9090 | live map, poses, people, predictions, risk, explanations; e-stop topic and safety services | `src/control_center/bridge` (`autocobots_bridge`) |
| REST API (FastAPI) | 8000 | stored runs, replay, incident history, operator commands with an audit log; serves the operator UI at `/` | `src/control_center/backend` (`autocobots_backend`) |
| Operator UI (React + roslibjs) | 8000 (built) / 5173 (dev) | live dashboard, replay, incidents, e-stop and profile | `src/control_center/frontend`, see its README |

Both listen on **127.0.0.1** by default.

## Starting

```bash
sudo apt install ros-jazzy-rosbridge-suite python3-fastapi python3-uvicorn python3-httpx nodejs npm
colcon build --packages-select autocobots_bridge && source install/setup.bash

export AUTOCOBOTS_API_TOKEN=$(python3 -c 'import secrets; print(secrets.token_urlsafe(24))')
scripts/control_center.sh              # bridge + API + UI, connected to ROS
scripts/control_center.sh --api-only   # stored runs only, no ROS needed
# operator UI: http://127.0.0.1:8000/
```

You can also start each one on its own:

```bash
ros2 launch autocobots_bridge bridge.launch.py [address:=127.0.0.1] [port:=9090]
PYTHONPATH=src/control_center/backend python3 -m autocobots_backend --ros --import-results
```

Interactive OpenAPI docs are at `http://127.0.0.1:8000/docs`.

In Docker, `docker-compose.yml` publishes 9090 and 8000 on the host's loopback only. Inside the container, run `scripts/control_center.sh --docker`. This makes the services listen on 0.0.0.0 inside the container, which the port mapping needs.

## Security model

- **Network**: both services listen on loopback only. Use `address:=0.0.0.0` or `--host 0.0.0.0` only on a trusted network. Neither rosbridge nor the API uses TLS.
- **rosbridge allowlist** (`config/bridge.yaml`, generated from `autocobots_bridge/allowlist.py`):
  - Topics: only the monitoring topics plus `/safety/estop`.
  - Services: `/safety/set_behavior_profile` and `/safety/reset`.
  - Parameters: read access to `/safety_layer:use_risk`, `/safety_layer:use_hold` and `/behavior_profiles:*`.
  - Velocity topics (`/cmd_vel*`), `/clock`, `/ground_truth/*`, Nav2 actions and parameter services are not reachable, so a browser cannot drive the robot directly.
  - An empty glob would allow everything; the tests check that every glob is non-empty.
- **rosbridge has no read-only mode.** A client may publish to any allowed topic, which in practice means only `/safety/estop`. Stopping the robot is always allowed. Releasing the e-stop through the bridge cannot be blocked, so use the REST API when you need authentication and an audit trail.
- **REST API**:
  - Read endpoints are open.
  - Every write or command endpoint needs `Authorization: Bearer $AUTOCOBOTS_API_TOKEN`. If the token is not set, those endpoints return 403.
  - The only exception is pressing the e-stop (`{"pressed": true}`), which never needs a token.
  - Every command, including failed ones, is stored in the `commands` table (`GET /api/commands`).

## rosbridge topics and services

| Name | Type | Direction |
|---|---|---|
| `/map`, `/map_metadata` | `nav_msgs/OccupancyGrid`, `nav_msgs/MapMetaData` | subscribe |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | subscribe |
| `/scan` | `sensor_msgs/LaserScan` | subscribe |
| `/odom` | `nav_msgs/Odometry` | subscribe |
| `/plan` | `nav_msgs/Path` | subscribe |
| `/perception/tracked_persons`, `/perception/classified_persons` | `autocobots_interfaces/TrackedPersonArray` | subscribe |
| `/prediction/trajectories` | `autocobots_interfaces/PredictedTrajectoryArray` | subscribe |
| `/safety/risk` | `autocobots_interfaces/RiskAssessment` | subscribe |
| `/safety/explanations` | `autocobots_interfaces/SafetyExplanation` | subscribe |
| `/safety/state` | `std_msgs/String` | subscribe |
| `/safety/active_profile` | `std_msgs/String` (JSON: `active_profile`, `description`, `default_max_speed_mps`, `roles`) | subscribe |
| `/navigation/human_aware_state` | `std_msgs/String` (`CLEAR\|SLOW\|YIELD cap=… track=… role=… clearance=… reason=…`, #48) | subscribe |
| `/speed_limit` | `nav2_msgs/SpeedLimit` (0 = no limit) | subscribe |
| `/safety/estop` | `std_msgs/Bool` (`true` = stop) | publish |
| `/safety/reset` | `std_srvs/Trigger` | service |
| `/safety/set_behavior_profile` | `autocobots_interfaces/SetBehaviorProfile` | service |

roslibjs example:

```js
const ros = new ROSLIB.Ros({ url: 'ws://127.0.0.1:9090' });
new ROSLIB.Topic({ ros, name: '/safety/explanations',
                   messageType: 'autocobots_interfaces/msg/SafetyExplanation' })
  .subscribe(m => console.log(m.reason_code, m.text));
```

## REST endpoints

| Method | Path | Token | Description |
|---|---|---|---|
| GET | `/api/health` | - | version, ROS connected, live run id, whether writes are enabled |
| GET | `/api/runs?scenario=&kind=&limit=&offset=` | - | run list with incident count |
| GET | `/api/runs/{id}` | - | run details plus `run_info.json` / `metrics.json` (NaN is returned as null) |
| POST | `/api/runs/import` | ✓ | import every run directory under `data/results` (re-import replaces) |
| POST | `/api/runs` | ✓ | create an external run `{name, scenario?}` |
| DELETE | `/api/runs/{id}` | ✓ | delete a run and its data |
| GET | `/api/runs/{id}/replay?speed=&t0=&t1=&kinds=pose,humans,explanation,risk` | - | NDJSON stream sorted by time; `speed=1` plays at real time, `0` returns everything at once |
| GET | `/api/runs/{id}/risk`, `/api/runs/{id}/explanations` | - | time series |
| POST | `/api/runs/{id}/risk`, `/api/runs/{id}/explanations` | ✓ | add telemetry |
| GET | `/api/incidents?run_id=&reason_code=&min_action=1` | - | safety decisions (1 SLOW_DOWN … 5 EMERGENCY_STOP) |
| GET | `/api/incidents/summary` | - | counts by reason_code and action |
| POST | `/api/estop` `{pressed}` | release only | press or release the operator e-stop (`/safety/estop`) |
| POST | `/api/estop/reset` | ✓ | `/safety/reset` |
| POST | `/api/profile` `{profile}` | ✓ | `/safety/set_behavior_profile` |
| GET | `/api/commands` | ✓ | command audit log |

Commands return 503 when the backend was started without `--ros`.

Replay event format (one JSON object per line):

```json
{"type":"pose","t":10.0,"x":0.0,"y":0.0,"yaw":0.0}
{"type":"humans","t":10.0,"people":[{"track_id":1,"role":2,"x":3.0,"y":1.0,"vx":0.0,"vy":-1.0}]}
{"type":"explanation","t":11.5,"action":2,"action_name":"YIELD","reason_code":"YIELD_TO_CHILD","text":"...","tracks":[1]}
{"type":"risk","t":11.5,"level":3,"score":0.8,"min_distance_m":0.9,"ttc_s":1.2,"dominant_track":1}
```

## Data sources

- **Recorded runs**: every directory under `data/results` that contains `run_info.json` (from `scripts/nav_smoke_test.sh`). The importer reads:
  - `metrics.json`
  - `metrics/ground_truth.csv` and `metrics/humans.csv`
  - the explanation audit log `*explanations*.jsonl` (the `log_file` of the explanation node, #49)
- **Live data** (`--ros`): `/safety/explanations` (every message) and `/safety/risk` (throttled to 2 Hz, except that HIGH and CRITICAL are always kept) are stored under a `live/<date_time>` run.
- **Database**: `data/control_center/control_center.db` (SQLite, git-ignored).

## Tests and verification (#55)

| Level | What | Where | Runs in CI |
|---|---|---|---|
| Static | rosbridge allowlist: YAML matches `allowlist.py`; UI topics allowed; `/cmd_vel*`, `/clock` and `/ground_truth/*` blocked; globs never empty | `tests/control_center/test_bridge.py` | ✓ |
| Unit | store, importer (NaN, torn JSONL), replay ordering, REST endpoints, token rules, audit log, UI static serving | `tests/control_center/test_backend.py` | ✓ |
| Integration (HTTP) | real uvicorn server: UI and API on one port, dashboard flow, paced replay, live ingest while reading | `tests/control_center/test_e2e_http.py` | ✓ |
| Integration (ROS) | `RosGateway` against a fake safety stack: e-stop topic, reset and profile services (including missing services), explanation and risk ingest with throttling | `tests/control_center/test_ros_gateway.py` | ✓ (after colcon build) |
| UI unit / component | TF chains, map maths, parsers, replay timeline, live reducer, map drawing, controls, panels, App flows | `src/control_center/frontend/src/**/*.test.*` (`npm test`, vitest) | ✓ (`frontend` job) |
| Browser end-to-end | built UI in headless Chromium against the real backend: e-stop press and release, import, replay, incident jump | `tests/control_center/test_ui_browser.py` | optional, skipped without Playwright |
| System smoke | bridge + backend + UI against ROS 2 on an isolated domain: health, import, replay, UI, e-stop reaches `/safety/estop`, token rules, audit log, live explanations stored, roslib client receives topics through rosbridge, `/cmd_vel` from a rosbridge client blocked | `scripts/control_center_smoke.sh` (`--no-ros` for the HTTP part) | manual |

```bash
./scripts/test.sh -k control_center                 # Python tests
(cd src/control_center/frontend && npm test)         # UI tests
./scripts/control_center_smoke.sh                    # full system smoke (built + sourced workspace)
```

The smoke test uses ports 18000 and 19090, a random `ROS_DOMAIN_ID` between 60 and 99, and a temporary database, so it can run next to a simulation. Each check prints PASS, FAIL or SKIP. When a check fails, the logs are kept and their path is printed.
