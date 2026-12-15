#!/usr/bin/env bash
# Milestone 4 perception evaluation (issue #34).
#
# Runs the full perception chain (perception_demo.launch.py, headless) once per scenario,
# records tracks + ground truth with perception_recorder, then computes MOTA / MOTP / IDF1
# and role accuracy with evaluate_perception into summary report.{md,json}.
#
#   bash scripts/perception_eval.sh
#   SCENARIOS="crossing_person" DURATION=60 bash scripts/perception_eval.sh
#
# Outputs: data/results/perception_eval/<timestamp>/<scenario>/{perception.jsonl,launch.log}
#          data/results/perception_eval/<timestamp>/report.{md,json}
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
export AUTOCOBOTS_REPO_ROOT="$REPO_ROOT"

SCENARIOS="${SCENARIOS:-crossing_person dynamic_warehouse person_dataset}"
DURATION="${DURATION:-90}"           # seconds of simulation per scenario (wall clock)
ROOT="${PERCEPTION_EVAL_DIR:-$REPO_ROOT/data/results/perception_eval/$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$ROOT" || exit 1
echo "[perception_eval] output: $ROOT  scenarios: $SCENARIOS  duration: ${DURATION}s"

runs=()
for scenario in $SCENARIOS; do
    run="$ROOT/$scenario"
    mkdir -p "$run"
    echo "================ $scenario ================"
    # SIGINT lets the recorder flush its file; KILL only if it does not stop.
    timeout -s INT -k 20 "$DURATION" ros2 launch autocobots_runner perception_demo.launch.py \
        scenario:="$scenario" headless:=true record:=true output_dir:="$run" \
        > "$run/launch.log" 2>&1
    lines=$(wc -l < "$run/perception.jsonl" 2>/dev/null || echo 0)
    echo "[perception_eval] $scenario: $lines recorded messages"
    [[ "$lines" -gt 0 ]] && runs+=("$run/perception.jsonl")
    pkill -f "gz sim" >/dev/null 2>&1
    sleep 5   # let Gazebo / DDS shut down completely between runs
done

if [[ ${#runs[@]} -eq 0 ]]; then
    echo "[perception_eval] nothing recorded; see $ROOT/*/launch.log" >&2
    exit 1
fi
ros2 run autocobots_metrics evaluate_perception "${runs[@]}" --output "$ROOT"
echo "[perception_eval] report: $ROOT/report.md"
