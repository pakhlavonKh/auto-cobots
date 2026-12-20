#!/usr/bin/env bash
# Headless end-to-end check of Milestone 2 (Gazebo + SLAM localization + Nav2 + ATE/RPE metrics),
# optionally under a Milestone 3 dynamic scenario.
#
# 1. locates a serialized posegraph (POSEGRAPH env var, latest under data/results/, or builds one via smoke_test.sh)
# 2. launches navigation_demo headless with scripted Nav2 goal route and trajectory recording
# 3. runs slice_check against nav_slice_requirements.yaml (dynamic_slice_requirements.yaml with a scenario)
# 4. waits for Nav2 route completion (unless NAV_WAIT_ROUTE=0)
# 5. saves the occupancy map the stack ended with
# 6. gracefully stops the session so trajectory_recorder flushes CSV/TUM logs
# 7. evaluates ATE & RPE (+ human separation with a scenario) via autocobots_metrics evaluate_run
# 8. measures map ghosting against the true static scene via autocobots_metrics map_ghosting
#
# Environment:
#   SCENARIO=<name|yaml>      Milestone 3 scenario (default: none = static world, Milestone 2 behaviour)
#   NAV_LOCALIZER=slam_toolbox|slam_mapping   (default slam_toolbox = localization on a prior pose graph)
#   NAV_GATE_METRICS=1|0      fail on ATE/RPE thresholds (default 1; the degradation baseline uses 0)
#   NAV_OUT_DIR=<dir>         output directory (default data/results/nav_smoke/<timestamp>)
#   NAV_HUMAN_AWARE=1         human-aware navigation (issue #48; perception, risk, yield, social costmap)
#   NAV_RECORD_BAG=1          record the run as a rosbag2 (issue #57) into NAV_BAG_PATH
#                             (default data/rosbags/nav_smoke/<timestamp>_<scenario>);
#                             NAV_BAG_PROFILE=light|full (full adds the RGB-D images)
#   NAV_BASELINE=<name>       navigation baseline (issue #56): static_map | stop_and_wait | autocobots;
#                             fixes the localizer and the subsystem switches (overrides the variables above)
#
# Outputs: $NAV_OUT_DIR (git-ignored). Exit 0 = all checks passed.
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
GATE_METRICS="${NAV_GATE_METRICS:-1}"
SCENARIO="${SCENARIO:-}"
[ "$SCENARIO" = "none" ] && SCENARIO=""
LOCALIZER="${NAV_LOCALIZER:-slam_toolbox}"
BASELINE="${NAV_BASELINE:-}"
if [ -n "$BASELINE" ]; then
    BASELINE_ARGS="$(ros2 run autocobots_baselines baseline_info "$BASELINE")" || {
        echo "[nav_smoke] FAIL: unknown NAV_BASELINE=$BASELINE"; exit 1; }
    LOCALIZER="$(printf '%s\n' "$BASELINE_ARGS" | sed -n 's/^localizer:=//p')"
fi
SLAM_MODE="${SLAM_MODE:-baseline}"
ENABLE_EKF="${ENABLE_EKF:-false}"

OUT="${NAV_OUT_DIR:-$REPO_ROOT/data/results/nav_smoke/$(date +%Y%m%d_%H%M%S)}"
METRICS_DIR="$OUT/metrics"
mkdir -p "$METRICS_DIR" || exit 1
RUNNER_SHARE="$(ros2 pkg prefix autocobots_runner)/share/autocobots_runner"
GAZEBO_SHARE="$(ros2 pkg prefix autocobots_gazebo)/share/autocobots_gazebo"
if [ -n "$SCENARIO" ]; then
    REQUIREMENTS="$RUNNER_SHARE/config/dynamic_slice_requirements.yaml"
else
    REQUIREMENTS="$RUNNER_SHARE/config/nav_slice_requirements.yaml"
fi

LAUNCH_EXTRA=()
# ros2 launch rejects empty values ("scenario:="), so only pass it when set.
[ -n "$SCENARIO" ] && LAUNCH_EXTRA+=("scenario:=$SCENARIO")
# NAV_HUMAN_AWARE=1: human-aware navigation (issue #48)
[ "${NAV_HUMAN_AWARE:-0}" = "1" ] && LAUNCH_EXTRA+=("human_aware:=true")
# NAV_BASELINE: navigation_demo applies the baseline's arguments itself (issue #56)
[ -n "$BASELINE" ] && LAUNCH_EXTRA+=("baseline:=$BASELINE")
BAG_PATH=""
if [ "${NAV_RECORD_BAG:-0}" = "1" ]; then
    BAG_PATH="${NAV_BAG_PATH:-$REPO_ROOT/data/rosbags/nav_smoke/$(date +%Y%m%d_%H%M%S)_${SCENARIO:-static}}"
    LAUNCH_EXTRA+=("record_bag:=true" "bag_profile:=${NAV_BAG_PROFILE:-light}" "bag_path:=$BAG_PATH")
fi
POSEGRAPH="${POSEGRAPH:-}"
if [ "$LOCALIZER" = "slam_toolbox" ]; then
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
    LAUNCH_EXTRA+=("posegraph:=$POSEGRAPH")
elif [ "$LOCALIZER" != "slam_mapping" ]; then
    echo "[nav_smoke] FAIL: unsupported NAV_LOCALIZER=$LOCALIZER"
    exit 1
fi

wait_for_gazebo_exit() {
    # A Gazebo server that is still shutting down shares the world name (and /clock)
    # with the next run, which makes ROS time jump backwards and breaks TF.
    for _ in $(seq 1 30); do
        pgrep -f "gz sim" >/dev/null 2>&1 || return 0
        sleep 0.5
    done
    echo "[nav_smoke] Gazebo still running after 15 s; killing it"
    pkill -KILL -f "gz sim" 2>/dev/null || true
    sleep 1
}

if pgrep -f "gz sim" >/dev/null 2>&1; then
    echo "[nav_smoke] waiting for a previous Gazebo instance to exit"
    wait_for_gazebo_exit
fi

echo "[nav_smoke] output:    $OUT"
echo "[nav_smoke] scenario:  ${SCENARIO:-none}"
[ -n "$BASELINE" ] && echo "[nav_smoke] baseline:  $BASELINE"
[ -n "$BAG_PATH" ] && echo "[nav_smoke] rosbag2:   $BAG_PATH (${NAV_BAG_PROFILE:-light})"
echo "[nav_smoke] localizer: $LOCALIZER (slam_mode=$SLAM_MODE, enable_ekf=$ENABLE_EKF) ${POSEGRAPH:+(posegraph: $POSEGRAPH)}"
# setsid: the launch gets its own process group so that every node it started
# (including orphans) can be stopped together at the end.
setsid ros2 launch autocobots_runner navigation_demo.launch.py \
    headless:=true rviz:=false drive:=true record_metrics:=true \
    localizer:="$LOCALIZER" slam_mode:="$SLAM_MODE" enable_ekf:="$ENABLE_EKF" \
    metrics_dir:="$METRICS_DIR" \
    "${LAUNCH_EXTRA[@]}" \
    > "$OUT/launch.log" 2>&1 &
LAUNCH_PID=$!

stop_launch() {
    if [ -n "${LAUNCH_PID:-}" ] && kill -0 "$LAUNCH_PID" 2>/dev/null; then
        echo "[nav_smoke] shutting down launch"
        pkill -TERM -f "trajectory_recorder.*output_dir:=$METRICS_DIR" 2>/dev/null || true
        if [ -n "$BAG_PATH" ]; then
            # stop the bag first and let rosbag2 finish writing (metadata.yaml)
            pkill -INT -f "bag_record --output $BAG_PATH" 2>/dev/null || true
            for _ in $(seq 1 40); do
                pgrep -f "bag_record --output $BAG_PATH" >/dev/null 2>&1 || break; sleep 0.5
            done
        fi
        sleep 1
        kill -TERM "$LAUNCH_PID" 2>/dev/null
        for _ in $(seq 1 40); do kill -0 "$LAUNCH_PID" 2>/dev/null || break; sleep 0.5; done
        kill -KILL "$LAUNCH_PID" 2>/dev/null
    fi
    if [ -n "${LAUNCH_PID:-}" ]; then
        kill -TERM -- "-$LAUNCH_PID" 2>/dev/null || true
        sleep 1
        kill -KILL -- "-$LAUNCH_PID" 2>/dev/null || true
    fi
    pkill -f "gz sim" 2>/dev/null || true
    pkill -f "ruby.*gz" 2>/dev/null || true
    wait_for_gazebo_exit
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
    -p requirements_file:="$REQUIREMENTS" \
    -p duration_s:=10.0 -p report_file:="$OUT/slice_check.json" | tee "$OUT/slice_check.txt"
SLICE_OK=${PIPESTATUS[0]}

ROUTE_OK=0
if [ "$WAIT_ROUTE" = "1" ]; then
    echo "[nav_smoke] waiting up to ${ROUTE_TIMEOUT_S}s for Nav2 route to finish"
    ROUTE_OK=1
    for _ in $(seq 1 "$ROUTE_TIMEOUT_S"); do
        if grep -q "Nav route complete" "$OUT/launch.log"; then ROUTE_OK=0; break; fi
        if grep -qE "Nav goal .* failed|Nav goal .* was rejected|Timeout \(|nav_route.*fatal|Nav2 readiness timeout" "$OUT/launch.log"; then break; fi
        if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then break; fi
        sleep 1
    done
    grep -E "nav_route.*(-> Nav goal|Reached Nav goal|Nav route complete|Timeout|failed|fatal)" "$OUT/launch.log" \
        | tail -n 20
fi

# Save the occupancy map the stack ended with (input of the ghosting metric).
timeout 40 ros2 run nav2_map_server map_saver_cli -f "$OUT/map" \
    --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0 > "$OUT/map_saver.log" 2>&1 \
    || echo "[nav_smoke] WARN: map could not be saved (see map_saver.log)"

# Gracefully stop launch so trajectory_recorder flushes CSV/TUM logs before evaluation.
stop_launch
LAUNCH_PID=""

METRICS_OK=1
if [ -f "$METRICS_DIR/ground_truth.csv" ]; then
    GATES=()
    if [ "$GATE_METRICS" = "1" ]; then
        GATES=(--min-samples "$MIN_SAMPLES" --max-ate-rmse "$MAX_ATE_RMSE" --max-rpe-rmse "$MAX_RPE_RMSE")
    fi
    ros2 run autocobots_metrics evaluate_run "$METRICS_DIR" \
        --json "$OUT/metrics.json" --text "$OUT/metrics.txt" "${GATES[@]}"
    METRICS_OK=$?
else
    echo "[nav_smoke] FAIL: ground_truth.csv was not recorded in $METRICS_DIR"
fi

if [ -f "$OUT/map.yaml" ]; then
    ros2 run autocobots_metrics map_ghosting "$OUT/map.yaml" \
        --world "$GAZEBO_SHARE/worlds/warehouse.sdf" \
        --sim-config "$GAZEBO_SHARE/config/simulation.yaml" \
        --scenario "${SCENARIO:-none}" --humans "$METRICS_DIR/humans.csv" \
        --json "$OUT/map_ghosting.json" --text "$OUT/map_ghosting.txt" \
        || echo "[nav_smoke] WARN: map_ghosting failed"
fi

GOALS_REACHED=$(grep -c "Reached Nav goal" "$OUT/launch.log" || true)
GOALS_TOTAL=$(python3 -c "import yaml,sys; print(len(yaml.safe_load(open(sys.argv[1]))['goals']))" \
    "$RUNNER_SHARE/config/nav_route.yaml" 2>/dev/null || echo "?")
python3 - "$OUT/run_info.json" <<EOF
import json, sys
json.dump({
    'scenario': '${SCENARIO:-none}',
    'localizer': '$LOCALIZER',
    'baseline': '${BASELINE:-}',
    'bag': '${BAG_PATH:-}',
    'posegraph': '${POSEGRAPH}',
    'slice_ok': $([ "$SLICE_OK" = 0 ] && echo True || echo False),
    'route_ok': $([ "$ROUTE_OK" = 0 ] && echo True || echo False),
    'metrics_ok': $([ "$METRICS_OK" = 0 ] && echo True || echo False),
    'goals_reached': int('${GOALS_REACHED:-0}' or 0),
    'goals_total': '${GOALS_TOTAL}',
    'git_commit': '$(git -C "$REPO_ROOT" rev-parse --short HEAD 2>/dev/null || echo unknown)',
}, open(sys.argv[1], 'w'), indent=2)
EOF

echo
echo "[nav_smoke] scenario:    ${SCENARIO:-none} (localizer: $LOCALIZER)"
echo "[nav_smoke] slice_check: $([ "$SLICE_OK" = 0 ] && echo PASS || echo FAIL)"
[ "$WAIT_ROUTE" = "1" ] && echo "[nav_smoke] nav_route:   $([ "$ROUTE_OK" = 0 ] && echo PASS || echo FAIL) (${GOALS_REACHED}/${GOALS_TOTAL} goals)"
echo "[nav_smoke] metrics:     $([ "$METRICS_OK" = 0 ] && echo PASS || echo FAIL)"
[ "$SLICE_OK" = 0 ] && [ "$ROUTE_OK" = 0 ] && [ "$METRICS_OK" = 0 ]
