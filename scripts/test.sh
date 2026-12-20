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
# The ROS launch_testing pytest plugins (loaded once ROS is sourced) import every test file
# while collecting; a module-level pytest.skip there (e.g. an optional dependency missing)
# then skips the whole directory and pytest exits 5 with "no tests collected". The repository
# has no launch tests, so the plugins are disabled.
python3 -m pytest tests -p no:cacheprovider -p no:launch_testing -p no:launch_ros "$@"
