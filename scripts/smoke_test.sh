#!/usr/bin/env bash
# Headless end-to-end check of milestone 1 (Gazebo + LiDAR + odometry + SLAM).
#
# 1. launches mapping_demo headless with the scripted mapping route
# 2. runs slice_check (topics, types, rates, TF chain map->odom->base_link->laser)
# 3. waits for the route to finish (unless SMOKE_WAIT_ROUTE=0)
# 4. saves the map + pose graph and computes map statistics
# 5. checks the map against the static world (map_ghosting --max-ghost-other, issue #25)
#
# Outputs: data/results/smoke/<timestamp>/ (git-ignored). Exit 0 = all checks passed.
#   SMOKE_WAIT_ROUTE=0 scripts/smoke_test.sh     # quick run (~1 min)
#   scripts/smoke_test.sh                        # full route (several minutes)
set -uo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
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

WARMUP_S="${SMOKE_WARMUP_S:-30}"
ROUTE_TIMEOUT_S="${SMOKE_ROUTE_TIMEOUT_S:-1200}"
WAIT_ROUTE="${SMOKE_WAIT_ROUTE:-1}"
MIN_KNOWN_AREA="${SMOKE_MIN_KNOWN_AREA:-80}"
# Structural alignment gate (issue #25): occupied cells that no wall/rack/box of the
# static world explains. A map shifted by one aisle produced ~14.8 m^2.
MAX_GHOST_OTHER="${SMOKE_MAX_GHOST_OTHER:-1.0}"
OUT="$REPO_ROOT/data/results/smoke/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$OUT" || exit 1
RUNNER_SHARE="$(ros2 pkg prefix autocobots_runner)/share/autocobots_runner"

wait_for_gazebo_exit() {
    # A Gazebo server that is still shutting down shares the world name (and /clock)
    # with the next run, which makes ROS time jump backwards and mixes both runs' data.
    for _ in $(seq 1 30); do
        pgrep -f "gz sim" >/dev/null 2>&1 || return 0
        sleep 0.5
    done
    pkill -KILL -f "gz sim" 2>/dev/null
    sleep 1
}
wait_for_gazebo_exit

echo "[smoke] output: $OUT"
# setsid: own process group, so every node of this launch can be stopped together.
setsid ros2 launch autocobots_runner mapping_demo.launch.py headless:=true rviz:=false drive:=true \
    > "$OUT/launch.log" 2>&1 &
LAUNCH_PID=$!

cleanup() {
    echo "[smoke] shutting down"
    kill -INT "$LAUNCH_PID" 2>/dev/null
    for _ in $(seq 1 20); do kill -0 "$LAUNCH_PID" 2>/dev/null || break; sleep 0.5; done
    kill -KILL "$LAUNCH_PID" 2>/dev/null
    kill -TERM -- "-$LAUNCH_PID" 2>/dev/null
    sleep 1
    kill -KILL -- "-$LAUNCH_PID" 2>/dev/null
    pkill -f "gz sim" 2>/dev/null
    pkill -f "ruby.*gz" 2>/dev/null
    wait_for_gazebo_exit
}
trap cleanup EXIT

echo "[smoke] warming up for ${WARMUP_S}s"
sleep "$WARMUP_S"
if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    echo "[smoke] FAIL: launch exited early; see $OUT/launch.log"
    tail -n 40 "$OUT/launch.log"
    exit 1
fi

ros2 run autocobots_runner slice_check --ros-args \
    -p requirements_file:="$RUNNER_SHARE/config/slice_requirements.yaml" \
    -p duration_s:=10.0 -p report_file:="$OUT/slice_check.json" | tee "$OUT/slice_check.txt"
SLICE_OK=${PIPESTATUS[0]}

ROUTE_OK=0
if [ "$WAIT_ROUTE" = "1" ]; then
    echo "[smoke] waiting up to ${ROUTE_TIMEOUT_S}s for the mapping route to finish"
    ROUTE_OK=1
    for _ in $(seq 1 "$ROUTE_TIMEOUT_S"); do
        if grep -q "Route complete" "$OUT/launch.log"; then ROUTE_OK=0; break; fi
        if grep -qE "Timeout \(|waypoint_drive.*fatal" "$OUT/launch.log"; then break; fi
        sleep 1
    done
    grep -E "waypoint_drive.*(-> waypoint|Route complete|Timeout|clearance)" "$OUT/launch.log" \
        | tail -n 20
fi

MAP_DIR="$OUT" bash "$REPO_ROOT/scripts/save_map.sh" smoke > "$OUT/save_map.log" 2>&1
MAP_YAML="$(ls -d "$OUT"/smoke_*/map.yaml 2>/dev/null | head -n 1)"
MAP_OK=1
if [ -n "$MAP_YAML" ]; then
    ros2 run autocobots_runner map_stats "$MAP_YAML" --json "$OUT/map_stats.json" \
        --min-known-area "$MIN_KNOWN_AREA" | tee "$OUT/map_stats.txt"
    MAP_OK=${PIPESTATUS[0]}
    ls "$(dirname "$MAP_YAML")"/posegraph.posegraph >/dev/null 2>&1 \
        || { echo "[smoke] pose graph not serialized"; MAP_OK=1; }
    GAZEBO_SHARE="$(ros2 pkg prefix autocobots_gazebo)/share/autocobots_gazebo"
    ros2 run autocobots_metrics map_ghosting "$MAP_YAML" \
        --world "$GAZEBO_SHARE/worlds/warehouse.sdf" \
        --sim-config "$GAZEBO_SHARE/config/simulation.yaml" \
        --max-ghost-other "$MAX_GHOST_OTHER" \
        --json "$OUT/map_ghosting.json" | tee "$OUT/map_ghosting.txt"
    ALIGN_OK=${PIPESTATUS[0]}
else
    ALIGN_OK=1
    echo "[smoke] map was not saved; see $OUT/save_map.log"
    cat "$OUT/save_map.log"
fi

echo
echo "[smoke] slice_check: $([ "$SLICE_OK" = 0 ] && echo PASS || echo FAIL)"
[ "$WAIT_ROUTE" = "1" ] && echo "[smoke] route:       $([ "$ROUTE_OK" = 0 ] && echo PASS || echo FAIL)"
echo "[smoke] map:         $([ "$MAP_OK" = 0 ] && echo PASS || echo FAIL)"
echo "[smoke] alignment:   $([ "$ALIGN_OK" = 0 ] && echo PASS || echo FAIL) (ghost_other <= ${MAX_GHOST_OTHER} m^2)"
[ "$SLICE_OK" = 0 ] && [ "$ROUTE_OK" = 0 ] && [ "$MAP_OK" = 0 ] && [ "$ALIGN_OK" = 0 ]
