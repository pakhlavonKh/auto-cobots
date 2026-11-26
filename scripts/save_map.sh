#!/usr/bin/env bash
# Save the current SLAM Toolbox map while a mapping session is running.
#   scripts/save_map.sh [name]
# Writes to data/results/maps/<name>_<timestamp>/ (git-ignored):
#   map.pgm + map.yaml      occupancy grid (nav2_map_server format) -> view_map.launch.py
#   posegraph.posegraph/.data  SLAM Toolbox pose graph -> continue mapping / localization
#   run_info.yaml           git revision and configuration used
set -euo pipefail

NAME="${1:-warehouse}"
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ "$REPO_ROOT" == /mnt/* ]]; then
    COLCON_INSTALL_BASE="${COLCON_INSTALL_BASE:-$HOME/.cache/autocobots/install}"
fi
if ! command -v ros2 >/dev/null 2>&1; then
    INSTALL_BASE="${COLCON_INSTALL_BASE:-$REPO_ROOT/install}"
    set +u
    # shellcheck disable=SC1090
    source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
    # shellcheck disable=SC1091
    [ -f "$INSTALL_BASE/setup.bash" ] && source "$INSTALL_BASE/setup.bash"
    set -u
fi
STAMP="$(date +%Y%m%d_%H%M%S)"
OUT_DIR="${MAP_DIR:-$REPO_ROOT/data/results/maps}/${NAME}_${STAMP}"
mkdir -p "$OUT_DIR"

echo "[save_map] Saving occupancy grid to $OUT_DIR/map.{pgm,yaml}"
ros2 run nav2_map_server map_saver_cli -f "$OUT_DIR/map" \
    --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0

echo "[save_map] Serializing SLAM Toolbox pose graph"
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
    "{filename: '$OUT_DIR/posegraph'}"

{
    echo "created: $(date -Iseconds)"
    echo "git_commit: $(git -C "$REPO_ROOT" rev-parse HEAD 2>/dev/null || echo unknown)"
    echo "git_dirty: $([ -n "$(git -C "$REPO_ROOT" status --porcelain 2>/dev/null)" ] && echo true || echo false)"
    echo "slam_config: src/slam/baseline/config/slam_toolbox_mapping.yaml"
    echo "world: src/simulation/worlds/worlds/warehouse.sdf"
} > "$OUT_DIR/run_info.yaml"

echo "[save_map] Done: $OUT_DIR"
echo "Reproduce with:"
echo "  ros2 launch autocobots_slam view_map.launch.py map:=$OUT_DIR/map.yaml"
