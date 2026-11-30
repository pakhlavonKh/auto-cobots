#!/usr/bin/env bash
# Headless end-to-end check of Milestone 2 (Gazebo + SLAM localization + Nav2 + ATE/RPE metrics).
#
# 1. locates a serialized posegraph (POSEGRAPH env var, latest under data/results/, or builds one via smoke_test.sh)
# 2. launches navigation_demo headless with scripted Nav2 goal route and trajectory recording
# 3. runs slice_check against nav_slice_requirements.yaml
# 4. waits for Nav2 route completion (unless NAV_WAIT_ROUTE=0)
# 5. gracefully stops the session so trajectory_recorder flushes CSV/TUM logs
# 6. evaluates ATE & RPE metrics via autocobots_metrics evaluate_run
#
# Outputs: data/results/nav_smoke/<timestamp>/ (git-ignored). Exit 0 = all checks passed.
set -uo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export AUTOCOBOTS_REPO_ROOT="$REPO_ROOT"
if [[ "$REPO_ROOT" == /mnt/* ]]; then
    COLCON_INSTALL_BASE="${COLCON_INSTALL_BASE:-$HOME/.cache/autocobots/install}"
fi
INSTALL_BASE="${COLCON_INSTALL_BASE:-$REPO_ROOT/install}"
set +u
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
# shellcheck disable=SC1091
source "$INSTALL_BASE/setup.bash"
set -u

WARMUP_S="${NAV_SMOKE_WARMUP_S:-35}"
ROUTE_TIMEOUT_S="${NAV_ROUTE_TIMEOUT_S:-600}"
WAIT_ROUTE="${NAV_WAIT_ROUTE:-1}"
MAX_ATE_RMSE="${NAV_MAX_ATE_RMSE:-0.50}"
MAX_RPE_RMSE="${NAV_MAX_RPE_RMSE:-0.25}"
MIN_SAMPLES="${NAV_MIN_SAMPLES:-20}"

OUT="$REPO_ROOT/data/results/nav_smoke/$(date +%Y%m%d_%H%M%S)"
METRICS_DIR="$OUT/metrics"
mkdir -p "$METRICS_DIR" || exit 1
RUNNER_SHARE="$(ros2 pkg prefix autocobots_runner)/share/autocobots_runner"

POSEGRAPH="${POSEGRAPH:-}"
if [ -z "$POSEGRAPH" ]; then
    LATEST_PG="$(find "$REPO_ROOT/data/results/maps" "$REPO_ROOT/data/results/smoke" \
        -name "posegraph.posegraph" -type f -printf "%T@ %p\n" 2>/dev/null \
        | sort -rn | head -n 1 | cut -d' ' -f2-)"
    if [ -n "$LATEST_PG" ]; then
        POSEGRAPH="${LATEST_PG%.posegraph}"
    fi
fi

if [ -z "$POSEGRAPH" ] && [ "${AUTO_MAP:-1}" = "1" ]; then
    echo "[nav_smoke] No serialized posegraph found; running Milestone 1 smoke_test.sh first..."
    bash "$REPO_ROOT/scripts/smoke_test.sh" || exit 1
    LATEST_PG="$(find "$REPO_ROOT/data/results/smoke" -name "posegraph.posegraph" -type f -printf "%T@ %p\n" 2>/dev/null \
        | sort -rn | head -n 1 | cut -d' ' -f2-)"
    POSEGRAPH="${LATEST_PG%.posegraph}"
fi

if [ -z "$POSEGRAPH" ] || [ ! -f "${POSEGRAPH}.posegraph" ] || [ ! -f "${POSEGRAPH}.data" ]; then
    echo "[nav_smoke] FAIL: valid posegraph (.posegraph + .data) not found: $POSEGRAPH"
    exit 1
fi

echo "[nav_smoke] output:    $OUT"
echo "[nav_smoke] posegraph: $POSEGRAPH"
ros2 launch autocobots_runner navigation_demo.launch.py \
    headless:=true rviz:=false drive:=true record_metrics:=true \
    localizer:=slam_toolbox posegraph:="$POSEGRAPH" metrics_dir:="$METRICS_DIR" \
    > "$OUT/launch.log" 2>&1 &
LAUNCH_PID=$!

stop_launch() {
    if [ -n "${LAUNCH_PID:-}" ] && kill -0 "$LAUNCH_PID" 2>/dev/null; then
        echo "[nav_smoke] shutting down launch"
        pkill -TERM -f "trajectory_recorder.*output_dir:=$METRICS_DIR" 2>/dev/null || true
        sleep 1
        kill -TERM "$LAUNCH_PID" 2>/dev/null
        for _ in $(seq 1 40); do kill -0 "$LAUNCH_PID" 2>/dev/null || break; sleep 0.5; done
        kill -KILL "$LAUNCH_PID" 2>/dev/null
    fi
    pkill -f "gz sim" 2>/dev/null || true
    pkill -f "ruby.*gz" 2>/dev/null || true
}
trap stop_launch EXIT

echo "[nav_smoke] warming up for ${WARMUP_S}s"
sleep "$WARMUP_S"
if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    echo "[nav_smoke] FAIL: launch exited early; see $OUT/launch.log"
    tail -n 50 "$OUT/launch.log"
    exit 1
fi

ros2 run autocobots_runner slice_check --ros-args \
    -p requirements_file:="$RUNNER_SHARE/config/nav_slice_requirements.yaml" \
    -p duration_s:=10.0 -p report_file:="$OUT/slice_check.json" | tee "$OUT/slice_check.txt"
SLICE_OK=${PIPESTATUS[0]}

ROUTE_OK=0
if [ "$WAIT_ROUTE" = "1" ]; then
    echo "[nav_smoke] waiting up to ${ROUTE_TIMEOUT_S}s for Nav2 route to finish"
    ROUTE_OK=1
    for _ in $(seq 1 "$ROUTE_TIMEOUT_S"); do
        if grep -q "Nav route complete" "$OUT/launch.log"; then ROUTE_OK=0; break; fi
        if grep -qE "Nav goal .* failed|Timeout \(|nav_route.*fatal|Nav2 readiness timeout" "$OUT/launch.log"; then break; fi
        sleep 1
    done
    grep -E "nav_route.*(-> Nav goal|Reached Nav goal|Nav route complete|Timeout|failed|fatal)" "$OUT/launch.log" \
        | tail -n 20
fi

# Gracefully stop launch so trajectory_recorder flushes CSV/TUM logs before evaluation.
stop_launch
LAUNCH_PID=""

METRICS_OK=1
if [ -f "$METRICS_DIR/ground_truth.csv" ]; then
    ros2 run autocobots_metrics evaluate_run "$METRICS_DIR" \
        --json "$OUT/metrics.json" --text "$OUT/metrics.txt" \
        --min-samples "$MIN_SAMPLES" \
        --max-ate-rmse "$MAX_ATE_RMSE" \
        --max-rpe-rmse "$MAX_RPE_RMSE"
    METRICS_OK=$?
else
    echo "[nav_smoke] FAIL: ground_truth.csv was not recorded in $METRICS_DIR"
fi

echo
echo "[nav_smoke] slice_check: $([ "$SLICE_OK" = 0 ] && echo PASS || echo FAIL)"
[ "$WAIT_ROUTE" = "1" ] && echo "[nav_smoke] nav_route:   $([ "$ROUTE_OK" = 0 ] && echo PASS || echo FAIL)"
echo "[nav_smoke] metrics:     $([ "$METRICS_OK" = 0 ] && echo PASS || echo FAIL)"
[ "$SLICE_OK" = 0 ] && [ "$ROUTE_OK" = 0 ] && [ "$METRICS_OK" = 0 ]
