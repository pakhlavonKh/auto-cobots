#!/usr/bin/env bash
# Milestone 7 human-aware navigation evaluation (issue #48).
#
# Same runs as the Milestone 3 baseline (scripts/dynamic_baseline.sh, localization on the
# prior map, 4-goal inspection route), but with human_aware:=true: perception chain, risk,
# behavior profiles, role-aware /speed_limit, yielding through the safety layer and the
# social costmap layer. Compare summary.md with doc/architecture/milestone-3-*.md §6
# (contact 0.8-2.0 s, 0.55 m/s while violating a margin).
#
#   bash scripts/human_aware_eval.sh
#   SCENARIOS="crossing_person" bash scripts/human_aware_eval.sh
#
# Outputs: data/results/human_aware/<timestamp>/<scenario>__slam_toolbox/ + summary.{csv,md}
set -uo pipefail
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export NAV_HUMAN_AWARE=1
export SCENARIOS="${SCENARIOS:-crossing_person dynamic_warehouse}"
export LOCALIZERS="${LOCALIZERS:-slam_toolbox}"
export BASELINE_DIR="${BASELINE_DIR:-$REPO_ROOT/data/results/human_aware/$(date +%Y%m%d_%H%M%S)}"
exec bash "$REPO_ROOT/scripts/dynamic_baseline.sh"
