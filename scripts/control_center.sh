#!/usr/bin/env bash
# Start the Control Center back end (#52 rosbridge + #53 REST API).
#   scripts/control_center.sh              # bridge + API (ROS connected), local only
#   scripts/control_center.sh --api-only   # API only, stored runs, no ROS needed
#   scripts/control_center.sh --docker     # inside the container: listen on 0.0.0.0 so the
#                                          # 127.0.0.1-only port mappings of compose reach it
# Commands other than pressing the e-stop need a token:
#   export AUTOCOBOTS_API_TOKEN=$(python3 -c 'import secrets; print(secrets.token_urlsafe(24))')
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

ADDR=127.0.0.1
API_ONLY=0
for arg in "$@"; do
    case "$arg" in
        --api-only) API_ONLY=1 ;;
        --docker) ADDR=0.0.0.0 ;;
        -h|--help) sed -n '2,9p' "$0"; exit 0 ;;
        *) echo "unknown option: $arg" >&2; exit 2 ;;
    esac
done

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
echo "[control_center] API docs: http://127.0.0.1:8000/docs"
[ "$API_ONLY" = 0 ] && echo "[control_center] rosbridge: ws://127.0.0.1:9090"
wait -n
