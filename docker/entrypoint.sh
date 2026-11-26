#!/usr/bin/env bash
# Source ROS 2 and (if built) the AutoCobots workspace, then run the given command.
set -e
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
if [ -f "${COLCON_INSTALL_BASE:-/colcon/install}/setup.bash" ]; then
    source "${COLCON_INSTALL_BASE:-/colcon/install}/setup.bash"
fi
exec "$@"
