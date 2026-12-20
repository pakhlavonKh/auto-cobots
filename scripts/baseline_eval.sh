#!/usr/bin/env bash
# Navigation baselines over the warehouse scenarios (issue #56).
#
# Runs scripts/nav_smoke_test.sh once per (baseline, scenario) with NAV_BASELINE set, so every
# baseline gets exactly the same launch, route, recording and evaluation. The baseline table
# itself lives in autocobots_baselines (ros2 run autocobots_baselines baseline_info).
# Metric thresholds are reported, not enforced (NAV_GATE_METRICS=0).
#
#   bash scripts/baseline_eval.sh
#   BASELINES="stop_and_wait" SCENARIOS="crossing_person fallen_box" bash scripts/baseline_eval.sh
#   BASELINES="static_map stop_and_wait autocobots" bash scripts/baseline_eval.sh   # with reference
#
# Outputs: data/results/baselines/<timestamp>/<scenario>__<baseline>/ + summary.{csv,md}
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

BASELINES="${BASELINES:-static_map stop_and_wait}"
SCENARIOS="${SCENARIOS:-$(ros2 run autocobots_baselines baseline_info --scenarios)}"
ROOT="${BASELINE_DIR:-$REPO_ROOT/data/results/baselines/$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$ROOT" || exit 1

for b in $BASELINES; do
    ros2 run autocobots_baselines baseline_info "$b" > /dev/null || exit 2
done

echo "[baseline_eval] output:    $ROOT"
echo "[baseline_eval] baselines: $BASELINES"
echo "[baseline_eval] scenarios: $SCENARIOS"
FAILED=0
for baseline in $BASELINES; do
    for scenario in $SCENARIOS; do
        run="$ROOT/${scenario}__${baseline}"
        echo
        echo "================ $scenario / $baseline ================"
        SCENARIO="$scenario" NAV_BASELINE="$baseline" NAV_GATE_METRICS=0 NAV_OUT_DIR="$run" \
            bash "$REPO_ROOT/scripts/nav_smoke_test.sh" > "$run.log" 2>&1
        rc=$?
        [ "$rc" = 0 ] || FAILED=$((FAILED + 1))
        echo "[baseline_eval] exit=$rc -> $run"
        tail -n 5 "$run.log"
        sleep 3   # let Gazebo / DDS shut down completely between runs
    done
done

echo
ros2 run autocobots_metrics summarize_baseline "$ROOT" --title "Navigation baselines (issue #56)"
echo "[baseline_eval] runs with a failed check: $FAILED"
