#!/usr/bin/env bash
# Milestone 3 dynamic degradation baseline.
#
# Runs the unchanged Milestone 2 stack (slam_toolbox + Nav2) through scripts/nav_smoke_test.sh
# once per (scenario, localizer) pair and aggregates ATE/RPE, human separation and map
# ghosting into summary.{csv,md}. Metric thresholds are reported, not enforced
# (NAV_GATE_METRICS=0): the point is to quantify how the static baseline degrades.
#
#   bash scripts/dynamic_baseline.sh
#   SCENARIOS="static fallen_box" LOCALIZERS="slam_toolbox" bash scripts/dynamic_baseline.sh
#
# slam_toolbox = localization on the prior pose graph from smoke_test.sh;
# slam_mapping = online mapping during navigation (rolling global costmap, issue #26).
#
# Outputs: data/results/dynamic_baseline/<timestamp>/<scenario>__<localizer>/ + summary.{csv,md}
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

SCENARIOS="${SCENARIOS:-static crossing_person fallen_box blocked_aisle shifted_rack dynamic_warehouse}"
LOCALIZERS="${LOCALIZERS:-slam_toolbox slam_mapping}"
SLAM_MODE="${SLAM_MODE:-baseline}"
ENABLE_EKF="${ENABLE_EKF:-false}"
ROOT="${BASELINE_DIR:-$REPO_ROOT/data/results/dynamic_baseline/$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$ROOT" || exit 1

echo "[dynamic_baseline] output: $ROOT"
echo "[dynamic_baseline] scenarios: $SCENARIOS"
echo "[dynamic_baseline] localizers: $LOCALIZERS"
echo "[dynamic_baseline] slam_mode: $SLAM_MODE (enable_ekf=$ENABLE_EKF)"
for localizer in $LOCALIZERS; do
    for scenario in $SCENARIOS; do
        run="$ROOT/${scenario}__${localizer}"
        echo
        echo "================ $scenario / $localizer ($SLAM_MODE) ================"
        SCENARIO="$scenario" NAV_LOCALIZER="$localizer" SLAM_MODE="$SLAM_MODE" \
            ENABLE_EKF="$ENABLE_EKF" NAV_GATE_METRICS=0 NAV_OUT_DIR="$run" \
            bash "$REPO_ROOT/scripts/nav_smoke_test.sh" > "$run.log" 2>&1
        echo "[dynamic_baseline] exit=$? -> $run"
        tail -n 6 "$run.log"
        sleep 3   # let Gazebo / DDS shut down completely between runs
    done
done

echo
ros2 run autocobots_metrics summarize_baseline "$ROOT"
