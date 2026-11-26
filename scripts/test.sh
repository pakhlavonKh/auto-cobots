#!/usr/bin/env bash
# Run the automated test suite (static/unit tests; no simulator needed).
#   scripts/test.sh            # all tests
#   scripts/test.sh -k runner  # pytest selection
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ -f "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash" ]; then
    set +u
    # shellcheck disable=SC1090
    source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"   # provides the xacro Python module
    set -u
fi
cd "$REPO_ROOT"
python3 -m pytest tests -p no:cacheprovider "$@"
