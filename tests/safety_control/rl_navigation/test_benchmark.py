"""Tests for the 4-planner comparative benchmark (AC-51)."""

from __future__ import annotations

import csv
import json
from pathlib import Path

from autocobots_rl_navigation.benchmark import build_unseen_layout, plan_astar_path, run_benchmark
from autocobots_rl_navigation.layouts import build_builtin_layout


def test_astar_finds_collision_free_path() -> None:
    layout = build_builtin_layout('multi_rack')
    path = plan_astar_path(layout)
    assert len(path) >= 2
    assert path[-1] == layout.goal


def test_benchmark_logs_all_four_planners(tmp_path: Path) -> None:
    payload = run_benchmark(
        output_dir=tmp_path,
        rl_timesteps=1024,
        episodes_per_layout=1,
        seed=7,
    )
    planners = [s['planner'] for s in payload['summaries']]
    assert planners == ['astar', 'static_nav2', 'risk_aware_nav2', 'sb3_rl']

    # Verify all required metric keys and output files
    for s in payload['summaries']:
        assert 0.0 <= s['task_completion_rate'] <= 1.0
        assert 0.0 <= s['collision_rate'] <= 1.0
        assert 0.0 <= s['margin_violation_rate'] <= 1.0
        assert s['mean_energy_wh'] > 0.0
        assert 0.0 <= s['cross_layout_generalization_rate'] <= 1.0

    assert (tmp_path / 'comparison.json').is_file()
    assert (tmp_path / 'comparison.csv').is_file()
    assert (tmp_path / 'comparison.md').is_file()

    loaded = json.loads((tmp_path / 'comparison.json').read_text(encoding='utf-8'))
    assert len(loaded['summaries']) == 4
    with (tmp_path / 'comparison.csv').open(encoding='utf-8') as fh:
        rows = list(csv.DictReader(fh))
    assert len(rows) == 4
    assert build_unseen_layout().name == 'unseen_cross_aisle'
