#!/usr/bin/env bash
# End-to-end smoke test of the Control Center (#55): bridge + backend + UI, against ROS 2.
#   scripts/control_center_smoke.sh            # full test (needs: colcon build, sourced ROS)
#   scripts/control_center_smoke.sh --no-ros   # HTTP part only (backend + UI)
# Runs on its own ports (API 18000, rosbridge 19090), its own ROS_DOMAIN_ID and a temporary
# database, so it does not touch a running simulation or data/control_center.
# Exit code 0 = all checks passed; logs are kept in a temp dir when something fails.
set -uo pipefail
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

USE_ROS=1
[ "${1:-}" = "--no-ros" ] && USE_ROS=0
API_PORT=${SMOKE_API_PORT:-18000}
WS_PORT=${SMOKE_WS_PORT:-19090}
API="http://127.0.0.1:$API_PORT"
TMP="$(mktemp -d /tmp/cc_smoke.XXXXXX)"
export AUTOCOBOTS_API_TOKEN="smoke-$RANDOM$RANDOM"
export ROS_DOMAIN_ID=${SMOKE_DOMAIN_ID:-$((60 + RANDOM % 40))}
export PYTHONPATH="$REPO_ROOT/src/control_center/backend${PYTHONPATH:+:$PYTHONPATH}"
UI_DIR="$REPO_ROOT/src/control_center/frontend"
PASS=0; FAIL=0; SKIP=0; PIDS=()

ok()   { echo "  PASS  $1"; PASS=$((PASS + 1)); }
bad()  { echo "  FAIL  $1${2:+  ($2)}"; FAIL=$((FAIL + 1)); }
skip() { echo "  SKIP  $1${2:+  ($2)}"; SKIP=$((SKIP + 1)); }
check() { local name=$1; shift; if "$@" >/dev/null 2>&1; then ok "$name"; else bad "$name"; fi; }
code() { curl -s -o /dev/null -w '%{http_code}' "$@"; }
json() { python3 -c "import json,sys; d=json.load(sys.stdin); print($1)"; }
auth=(-H "Authorization: Bearer $AUTOCOBOTS_API_TOKEN")
post=(-X POST -H 'Content-Type: application/json')

cleanup() {
    for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null || true; done
    sleep 1
    for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null || true; done
    wait 2>/dev/null || true
    if [ "$FAIL" = 0 ]; then rm -rf "$TMP"; else echo "logs kept in $TMP"; fi
}
trap cleanup EXIT INT TERM

echo "[smoke] temp dir $TMP, ROS_DOMAIN_ID=$ROS_DOMAIN_ID"

# ---------------------------------------------------------------- one synthetic recorded run
python3 - "$TMP/results" <<'PY'
import csv, json, os, sys
d = os.path.join(sys.argv[1], 'nav_smoke', 'crossing_person', 'smoke')
os.makedirs(os.path.join(d, 'metrics'))
json.dump({'scenario': 'crossing_person', 'goals_reached': 2, 'goals_total': 2},
          open(os.path.join(d, 'run_info.json'), 'w'))
with open(os.path.join(d, 'metrics', 'ground_truth.csv'), 'w', newline='') as fh:
    w = csv.writer(fh); w.writerow(['timestamp_s', 'x', 'y', 'yaw'])
    for i in range(20): w.writerow([i * 0.5, i * 0.2, 0, 0])
with open(os.path.join(d, 'metrics', 'humans.csv'), 'w', newline='') as fh:
    w = csv.writer(fh); w.writerow(['timestamp_s', 'track_id', 'role', 'x', 'y', 'vx', 'vy'])
    for i in range(20): w.writerow([i * 0.5, 1, 3, 3, 2 - i * 0.2, 0, -0.4])
with open(os.path.join(d, 'explanations.jsonl'), 'w') as fh:
    fh.write(json.dumps({'t': 4.0, 'action': 2, 'reason_code': 'YIELD_TO_CHILD',
                         'text': 'Yielding to a child', 'tracks': [1]}) + '\n')
PY

# ---------------------------------------------------------------- start services
if [ "$USE_ROS" = 1 ]; then
    set +u
    source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash" 2>/dev/null
    for ws in install /colcon/install; do [ -f "$ws/setup.bash" ] && source "$ws/setup.bash" && break; done
    set -u
    if ! ros2 pkg prefix autocobots_bridge >/dev/null 2>&1; then
        echo "[smoke] autocobots_bridge not found: run colcon build and source install/setup.bash"
        echo "        (or use --no-ros for the HTTP part only)"
        FAIL=1; exit 1
    fi
    ros2 launch autocobots_bridge bridge.launch.py port:="$WS_PORT" use_sim_time:=false \
        > "$TMP/bridge.log" 2>&1 &
    PIDS+=($!)
    ROS_FLAG=(--ros)
else
    ROS_FLAG=()
fi
python3 -m autocobots_backend --port "$API_PORT" --db "$TMP/cc.db" --results "$TMP/results" \
    --import-results "${ROS_FLAG[@]}" > "$TMP/backend.log" 2>&1 &
PIDS+=($!)
for _ in $(seq 60); do [ "$(code "$API/api/health")" = 200 ] && break; sleep 0.5; done

echo "[smoke] REST API"
check "backend answers /api/health" test "$(code "$API/api/health")" = 200
HEALTH="$(curl -s "$API/api/health")"
if [ "$USE_ROS" = 1 ]; then
    check "backend is connected to ROS" test "$(echo "$HEALTH" | json "d['ros']")" = True
fi
check "write endpoints enabled (token set)" test "$(echo "$HEALTH" | json "d['writes_enabled']")" = True
check "start-up import found the run" test "$(curl -s "$API/api/runs?kind=nav_smoke" | json 'len(d)')" = 1
RID="$(curl -s "$API/api/runs?kind=nav_smoke" | json "d[0]['id']")"
check "replay streams pose/humans/explanation" test \
    "$(curl -s "$API/api/runs/$RID/replay" | python3 -c 'import json,sys; print(sorted({json.loads(l)["type"] for l in sys.stdin if l.strip()}))')" \
    = "['explanation', 'humans', 'pose']"
check "incidents of the run" test "$(curl -s "$API/api/incidents?run_id=$RID" | json "d[0]['reason_code']")" = YIELD_TO_CHILD
check "import without token is refused (401)" test "$(code "${post[@]}" "$API/api/runs/import")" = 401
check "import with token works" test "$(code "${post[@]}" "${auth[@]}" "$API/api/runs/import")" = 200
check "API docs served" test "$(code "$API/docs")" = 200

echo "[smoke] operator UI"
if [ -f "$UI_DIR/dist/index.html" ]; then
    check "UI served at /" sh -c "curl -s '$API/' | grep -q 'id=\"root\"'"
    ASSET="$(curl -s "$API/" | grep -o '/assets/[^"]*\.js' | head -1)"
    check "UI bundle served" test "$(code "$API$ASSET")" = 200
else
    skip "UI served at /" "no build: cd src/control_center/frontend && npm ci && npm run build"
fi

if [ "$USE_ROS" = 1 ]; then
    for _ in $(seq 40); do (exec 3<>"/dev/tcp/127.0.0.1/$WS_PORT") 2>/dev/null && break; sleep 0.5; done
    check "rosbridge listens on $WS_PORT" bash -c "exec 3<>/dev/tcp/127.0.0.1/$WS_PORT"
    echo "[smoke] commands through ROS"
    timeout 15 ros2 topic echo --once /safety/estop std_msgs/msg/Bool > "$TMP/estop.txt" 2>&1 &
    ECHO=$!
    sleep 3
    check "e-stop press without token (200)" test "$(code "${post[@]}" -d '{"pressed": true}' "$API/api/estop")" = 200
    wait "$ECHO" 2>/dev/null
    check "/safety/estop received data: true" grep -q 'data: true' "$TMP/estop.txt"
    check "e-stop release without token is refused (401)" test "$(code "${post[@]}" -d '{"pressed": false}' "$API/api/estop")" = 401
    check "e-stop release with token (200)" test "$(code "${post[@]}" "${auth[@]}" -d '{"pressed": false}' "$API/api/estop")" = 200
    check "reset without a safety layer fails cleanly" test \
        "$(curl -s "${post[@]}" "${auth[@]}" "$API/api/estop/reset" | json "d['ok']")" = False
    check "commands are in the audit log" test \
        "$(curl -s "${auth[@]}" "$API/api/commands" | json "' '.join(c['argument'] or c['command'] for c in d)")" \
        = "reset release press"

    echo "[smoke] live telemetry and rosbridge"
    timeout 14 ros2 topic echo --once /cmd_vel geometry_msgs/msg/Twist > "$TMP/cmd_vel.txt" 2>&1 &
    CMDVEL=$!
    NODE_PID=""
    if command -v node >/dev/null && [ -d "$UI_DIR/node_modules/roslib" ]; then
        node "$UI_DIR/scripts/rosbridge_check.mjs" "ws://127.0.0.1:$WS_PORT" 20 > "$TMP/rosbridge_check.json" 2>"$TMP/rosbridge_check.err" &
        NODE_PID=$!
    fi
    sleep 2
    ros2 topic pub -r 2 -t 16 /safety/explanations autocobots_interfaces/msg/SafetyExplanation \
        "{action: 2, reason_code: SMOKE_TEST, text: 'smoke test', risk_score: 0.5, speed_limit_mps: 0.1}" \
        > "$TMP/pub.log" 2>&1
    LIVE="$(curl -s "$API/api/health" | json "d['live_run_id']")"
    check "live explanations stored by the backend" test \
        "$(curl -s "$API/api/incidents?run_id=$LIVE&reason_code=SMOKE_TEST" | json 'len(d) > 0')" = True
    if [ -n "$NODE_PID" ]; then
        if wait "$NODE_PID"; then ok "roslib client receives /safety/explanations via rosbridge"
        else bad "roslib client receives /safety/explanations via rosbridge" "$(cat "$TMP/rosbridge_check.json")"; fi
        wait "$CMDVEL"; RC=$?
        if [ "$RC" = 124 ] && ! grep -q 'linear' "$TMP/cmd_vel.txt"; then
            ok "/cmd_vel from a rosbridge client is blocked by the allowlist"
        else
            bad "/cmd_vel from a rosbridge client is blocked by the allowlist" "a Twist reached ROS"
        fi
    else
        kill "$CMDVEL" 2>/dev/null
        skip "rosbridge client checks" "needs node and src/control_center/frontend/node_modules (npm ci)"
    fi
fi

echo "[smoke] $PASS passed, $FAIL failed, $SKIP skipped"
[ "$FAIL" = 0 ]
