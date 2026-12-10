#!/usr/bin/env bash
# Generate the synthetic RGB-D + LiDAR pedestrian dataset (issue #29).
#
# For every scenario: start the headless Gazebo scenario (mannequins + ground truth),
# run dataset_capture (robot teleported to sampled viewpoints, labels from
# /ground_truth/humans), stop the simulation. Then build the train/val/test splits.
#
#   bash scripts/generate_person_dataset.sh                         # full dataset
#   DATASET_VIEWPOINTS=10 bash scripts/generate_person_dataset.sh   # quick check
#   DATASET_SKIP_CAPTURE=1 DATASET_NAME=<name> bash scripts/generate_person_dataset.sh   # re-split only
#
# Outputs (git-ignored):
#   data/synthetic/person_dataset/<name>/<scenario>/   raw frames (color, depth, instances, scan, labels)
#   data/synthetic/person_dataset/<name>/splits.json   frame ids per split
#   data/processed/person_dataset/<name>/              images/labels/annotations per split (YOLO + COCO)
# Exit 0 = every capture completed and the dataset was built.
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

SCENARIOS="${DATASET_SCENARIOS:-person_dataset dynamic_warehouse}"
VIEWPOINTS="${DATASET_VIEWPOINTS:-150}"
FRAMES_PER_VIEWPOINT="${DATASET_FRAMES_PER_VIEWPOINT:-2}"
SEED="${DATASET_SEED:-29}"
NAME="${DATASET_NAME:-$(date +%Y%m%d_%H%M%S)}"
WARMUP_S="${DATASET_WARMUP_S:-20}"
CAPTURE_TIMEOUT_S="${DATASET_CAPTURE_TIMEOUT_S:-3600}"
SKIP_CAPTURE="${DATASET_SKIP_CAPTURE:-0}"
BUILD_ARGS="${DATASET_BUILD_ARGS:-}"

RAW="$REPO_ROOT/data/synthetic/person_dataset/$NAME"
OUT="$REPO_ROOT/data/processed/person_dataset/$NAME"
mkdir -p "$RAW" || exit 1
SHARE="$(ros2 pkg prefix autocobots_dataset)/share/autocobots_dataset"

wait_for_gazebo_exit() {
    # A Gazebo server that is still shutting down shares /clock with the next run.
    for _ in $(seq 1 30); do
        pgrep -f "gz sim" >/dev/null 2>&1 || return 0
        sleep 0.5
    done
    pkill -KILL -f "gz sim" 2>/dev/null
    sleep 1
}

LAUNCH_PID=""
stop_launch() {
    [ -n "$LAUNCH_PID" ] || return 0
    kill -INT "$LAUNCH_PID" 2>/dev/null
    for _ in $(seq 1 20); do kill -0 "$LAUNCH_PID" 2>/dev/null || break; sleep 0.5; done
    kill -TERM -- "-$LAUNCH_PID" 2>/dev/null
    sleep 1
    kill -KILL -- "-$LAUNCH_PID" 2>/dev/null
    pkill -f "gz sim" 2>/dev/null
    wait_for_gazebo_exit
    LAUNCH_PID=""
}
trap stop_launch EXIT

ALL_OK=0
if [ "$SKIP_CAPTURE" != "1" ]; then
    i=0
    for SC in $SCENARIOS; do
        RUN_SEED=$((SEED + 1000 * i))
        i=$((i + 1))
        RUN_DIR="$RAW/$SC"
        if [ -e "$RUN_DIR/meta.json" ]; then
            echo "[dataset] $RUN_DIR already exists; choose another DATASET_NAME"
            exit 1
        fi
        mkdir -p "$RUN_DIR"
        wait_for_gazebo_exit
        echo "[dataset] scenario=$SC seed=$RUN_SEED viewpoints=$VIEWPOINTS -> $RUN_DIR"
        setsid ros2 launch autocobots_scenarios scenario_sim.launch.py scenario:="$SC" \
            headless:=true > "$RUN_DIR/launch.log" 2>&1 &
        LAUNCH_PID=$!
        sleep "$WARMUP_S"
        if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
            echo "[dataset] FAIL: simulation exited early; see $RUN_DIR/launch.log"
            tail -n 30 "$RUN_DIR/launch.log"
            ALL_OK=1
            LAUNCH_PID=""
            continue
        fi
        timeout --signal=INT "$CAPTURE_TIMEOUT_S" \
            ros2 run autocobots_dataset dataset_capture --ros-args \
            --params-file "$SHARE/config/capture.yaml" \
            -p scenario_file:="$SC" -p output_dir:="$RUN_DIR" -p run_id:="$SC" \
            -p seed:="$RUN_SEED" -p num_viewpoints:="$VIEWPOINTS" \
            -p frames_per_viewpoint:="$FRAMES_PER_VIEWPOINT" 2>&1 | tee "$RUN_DIR/capture.log"
        RC=${PIPESTATUS[0]}
        stop_launch
        if [ "$RC" != 0 ]; then
            echo "[dataset] FAIL: capture of $SC exited with $RC"
            ALL_OK=1
        fi
        ros2 run autocobots_dataset preview_person_dataset "$RUN_DIR" --out "$RUN_DIR/preview" \
            --count 12 --with-persons --seed "$RUN_SEED" > /dev/null 2>&1
    done
fi

echo "[dataset] building splits -> $OUT"
# shellcheck disable=SC2086
ros2 run autocobots_dataset build_person_dataset "$RAW" --output "$OUT" --seed "$SEED" \
    --splits-file "$RAW/splits.json" --overwrite $BUILD_ARGS 2>&1 | tee "$RAW/build.log"
BUILD_RC=${PIPESTATUS[0]}
[ "$BUILD_RC" = 0 ] || ALL_OK=1
[ -f "$OUT/stats.md" ] && cat "$OUT/stats.md"

echo "[dataset] raw:       $RAW"
echo "[dataset] processed: $OUT"
echo "[dataset] RESULT: $([ "$ALL_OK" = 0 ] && echo PASS || echo FAIL)"
exit "$ALL_OK"
