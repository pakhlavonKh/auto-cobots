"""Unit tests for autocobots_risk (AC-45)."""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

from autocobots_risk.estimator import (
    LEVEL_CRITICAL,
    LEVEL_NONE,
    PredictionMode,
    PredictionPointState,
    RiskConfig,
    RobotState,
    TrackState,
    assess_risk,
    mahalanobis_distance_2d,
)


def test_empty_scene_returns_none_level() -> None:
    res = assess_risk(RobotState(0.0, 0.0, 0.0, 0.5, 0.0), tracks=[], predictions=[])
    assert res.risk_score == 0.0
    assert res.level == LEVEL_NONE
    assert res.has_dominant_track is False
    assert res.time_to_collision_s < 0.0
    assert res.factor_names == ('distance', 'closing_speed', 'role', 'uncertainty')
    assert len(res.factor_values) == 4


def test_ttc_and_smooth_risk_growth_on_intersecting_path() -> None:
    """Risk grows smoothly as closing distance shrinks and TTC triggers when paths intersect."""
    robot = RobotState(0.0, 0.0, 0.0, vx=0.6, vy=0.0)
    scores = []
    for x_person in (6.0, 4.0, 2.5, 1.5, 0.8):
        tr = TrackState(track_id=1, role=1, x=x_person, y=0.0, vx=-0.4, vy=0.0)
        pred = PredictionMode(
            track_id=1,
            role=1,
            probability=1.0,
            points=[
                PredictionPointState(t, x_person - 0.4 * t, 0.0, (0.04, 0.0, 0.0, 0.04))
                for t in (0.5, 1.0, 1.5, 2.0, 2.5)
            ],
        )
        res = assess_risk(robot, [tr], [pred])
        scores.append(res.risk_score)
        if x_person <= 2.5:
            assert res.time_to_collision_s > 0.0

    # Strictly increasing risk as person gets closer
    for a, b in zip(scores[:-1], scores[1:]):
        assert b > a

    # Moving away -> no collision predicted
    tr_away = TrackState(track_id=2, role=1, x=3.0, y=0.0, vx=1.2, vy=0.0)
    res_away = assess_risk(robot, [tr_away], [])
    assert res_away.time_to_collision_s < 0.0

    # Direct contact -> CRITICAL (1.0)
    res_contact = assess_risk(robot, [TrackState(1, 1, 0.3, 0.0)], [])
    assert res_contact.risk_score == pytest.approx(1.0)
    assert res_contact.level == LEVEL_CRITICAL


def test_mahalanobis_ellipse_overlap_and_uncertainty_factor() -> None:
    """Higher predictive uncertainty at a near-miss increases ellipse overlap and risk."""
    maha_tight = mahalanobis_distance_2d(0.6, 0.0, (0.02, 0.0, 0.0, 0.02))
    maha_wide = mahalanobis_distance_2d(0.6, 0.0, (0.50, 0.0, 0.0, 0.50))
    assert maha_wide < maha_tight

    robot = RobotState(0.0, 0.0, 0.0, vx=0.5, vy=0.0)
    tr = TrackState(track_id=5, role=2, x=1.5, y=0.9, vx=-0.5, vy=0.0)
    pred_tight = PredictionMode(
        5, 2, 1.0, [PredictionPointState(1.0, 1.0, 0.9, (0.02, 0.0, 0.0, 0.02))]
    )
    pred_wide = PredictionMode(
        5, 2, 1.0, [PredictionPointState(1.0, 1.0, 0.9, (0.60, 0.0, 0.0, 0.60))]
    )

    r_tight = assess_risk(robot, [tr], [pred_tight])
    r_wide = assess_risk(robot, [tr], [pred_wide])
    assert r_wide.risk_score > r_tight.risk_score
    assert r_wide.factor_values[3] > r_tight.factor_values[3]  # uncertainty factor


def test_role_sensitivity_and_dominant_track_selection() -> None:
    robot = RobotState(0.0, 0.0, 0.0, vx=0.4, vy=0.0)
    r_worker = assess_risk(robot, [TrackState(1, 1, 2.0, 0.0, -0.2, 0.0)])
    r_visitor = assess_risk(robot, [TrackState(1, 2, 2.0, 0.0, -0.2, 0.0)])
    r_child = assess_risk(robot, [TrackState(1, 3, 2.0, 0.0, -0.2, 0.0)])

    assert r_child.risk_score > r_visitor.risk_score > r_worker.risk_score
    assert r_child.factor_values[2] > r_visitor.factor_values[2] > r_worker.factor_values[2]

    # Dominant track must pick the closer/higher-risk child (id=10) over far worker (id=1)
    combined = assess_risk(
        robot,
        [TrackState(1, 1, 6.0, 2.0, 0.0, 0.0), TrackState(10, 3, 1.8, 0.0, -0.3, 0.0)],
    )
    assert combined.has_dominant_track is True
    assert combined.dominant_track_id == 10


def test_risk_config_and_adr002(repo_root: str) -> None:
    cfg = yaml.safe_load(
        (Path(repo_root) / 'src/safety_control/risk/config/risk.yaml').read_text(encoding='utf-8')
    )['risk_estimator']['ros__parameters']
    assert cfg['output_topic'] == '/safety/risk'
    assert '/ground_truth' not in cfg['tracks_topic']
    assert '/ground_truth' not in cfg['predictions_topic']
