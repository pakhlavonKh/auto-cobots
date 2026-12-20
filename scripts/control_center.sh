#!/usr/bin/env bash
# Start the Control Center back end (#52 rosbridge + #53 REST API).
#   scripts/control_center.sh              # bridge + API (ROS connected), local only
#   scripts/control_center.sh --api-only   # API only, stored runs, no ROS needed
#   scripts/control_center.sh --docker     # inside the container: listen on 0.0.0.0 so the
#                                          # 127.0.0.1-only port mappings of compose reach it
#   scripts/control_center.sh --build-ui   # (re)build the operator UI first (needs Node.js >= 18)
# The UI is served at http://127.0.0.1:8000/ once src/control_center/frontend/dist exists.
# Commands other than pressing the e-stop need a token:
#   export AUTOCOBOTS_API_TOKEN=$(python3 -c 'import secrets; print(secrets.token_urlsafe(24))')
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

ADDR=127.0.0.1
API_ONLY=0
BUILD_UI=0
for arg in "$@"; do
    case "$arg" in
        --api-only) API_ONLY=1 ;;
        --docker) ADDR=0.0.0.0 ;;
        --build-ui) BUILD_UI=1 ;;
        -h|--help) sed -n '2,11p' "$0"; exit 0 ;;
        *) echo "unknown option: $arg" >&2; exit 2 ;;
    esac
done

UI_DIR="$REPO_ROOT/src/control_center/frontend"
if [ "$BUILD_UI" = 1 ] || { [ ! -f "$UI_DIR/dist/index.html" ] && command -v npm >/dev/null; }; then
    echo "[control_center] building the operator UI (npm)"
    (cd "$UI_DIR" && { [ -d node_modules ] || npm ci --no-audit --no-fund; } && npm run build) || echo "[control_center] UI build failed; continuing with the API only"
fi
[ -f "$UI_DIR/dist/index.html" ] || echo "[control_center] no UI build (install Node.js and run with --build-ui); API only"

set +u
[ -f "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash" ] && source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
for ws in install /colcon/install; do
    [ -f "$ws/setup.bash" ] && source "$ws/setup.bash" && break
done
set -u

export PYTHONPATH="$REPO_ROOT/src/control_center/backend${PYTHONPATH:+:$PYTHONPATH}"
pids=()
cleanup() { for p in "${pids[@]}"; do kill "$p" 2>/dev/null || true; done; wait 2>/dev/null || true; }
trap cleanup EXIT INT TERM

ROS_FLAG=()
if [ "$API_ONLY" = 0 ]; then
    ros2 launch autocobots_bridge bridge.launch.py address:="$ADDR" &
    pids+=($!)
    ROS_FLAG=(--ros)
fi
python3 -m autocobots_backend --host "$ADDR" --import-results "${ROS_FLAG[@]}" &
pids+=($!)
echo "[control_center] operator UI: http://127.0.0.1:8000/   API docs: http://127.0.0.1:8000/docs"
[ "$API_ONLY" = 0 ] && echo "[control_center] rosbridge: ws://127.0.0.1:9090"
wait -n
