#!/usr/bin/env bash
# Build all AutoCobots ROS 2 packages under src/.
# Build artefacts go to $COLCON_BUILD_BASE / $COLCON_INSTALL_BASE / $COLCON_LOG_PATH
# (set in the Docker image to /colcon/...); natively they default to build/, install/
# and log/colcon/ in the repository root (all git-ignored).
#   scripts/build.sh                      # build everything
#   scripts/build.sh --packages-select autocobots_runner
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# On WSL (/mnt/...), Windows DrvFs blocks CMake chmod/symlinks and paths may contain spaces;
# store colcon artifacts in the Linux filesystem unless overridden.
if [[ "$REPO_ROOT" == /mnt/* ]]; then
    export COLCON_BUILD_BASE="${COLCON_BUILD_BASE:-$HOME/.cache/autocobots/build}"
    export COLCON_INSTALL_BASE="${COLCON_INSTALL_BASE:-$HOME/.cache/autocobots/install}"
    export COLCON_LOG_PATH="${COLCON_LOG_PATH:-$HOME/.cache/autocobots/log}"
fi
# ROS setup scripts reference unset variables; temporarily disable nounset.
set +u
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
set -u
cd "$REPO_ROOT"

export COLCON_LOG_PATH="${COLCON_LOG_PATH:-$REPO_ROOT/log/colcon}"
colcon build \
    --base-paths src \
    --build-base "${COLCON_BUILD_BASE:-$REPO_ROOT/build}" \
    --install-base "${COLCON_INSTALL_BASE:-$REPO_ROOT/install}" \
    --symlink-install \
    "$@"

echo
echo "Build complete. Source the workspace with:"
echo "  source ${COLCON_INSTALL_BASE:-$REPO_ROOT/install}/setup.bash"
