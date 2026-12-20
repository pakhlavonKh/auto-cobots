"""End-to-end integration tests across all safety_control packages (AC-51):
risk -> behavior_profiles -> human_aware -> safety_layer -> explanations & rl_navigation.
"""

from __future__ import annotations

from pathlib import Path

from autocobots_behavior_profiles.profiles import BehaviorProfileManager
from autocobots_explanations.explainer import ProfileInfo, RiskInfo, explain
from autocobots_human_aware.policy import HumanAwarePolicy, Person, RobotPose
from autocobots_risk.estimator import (
    LEVEL_HIGH,
    RobotState as RiskRobot,
    TrackState,
    assess_risk,
)
from autocobots_rl_navigation.env import EnvConfig, WarehouseNavEnv
from autocobots_rl_navigation.layouts import WarehouseLayout, _wall_boxes
from autocobots_common.world_model import OrientedBox
from autocobots_safety_layer.supervisor import (
    HoldInput,
    RiskLimits,
    SafetySupervisor,
)


def test_risk_profiles_safety_layer_and_explanations_pipeline(repo_root: str) -> None:
    mgr = BehaviorProfileManager.from_yaml(Path(repo_root) / 'config/behavior_profiles.yaml')
    child_rule = mgr.rule_for_role('child')

    # Robot approaching a child 1.1 m ahead at 0.55 m/s
    risk_res = assess_risk(
        robot=RiskRobot(x=0.0, y=0.0, yaw=0.0, vx=0.55, vy=0.0),
        tracks=[TrackState(track_id=7, role=3, x=1.1, y=0.0, vx=0.0, vy=0.0)],
    )
    assert risk_res.level >= LEVEL_HIGH
    assert risk_res.has_dominant_track and risk_res.dominant_track_id == 7

    sup = SafetySupervisor(
        risk=RiskLimits(enabled=True),
        hold=HoldInput(enabled=True),
    )
    sup.on_scan([(5.0, 0.0)], t=1.0)
    sup.on_cmd(0.6, 0.0, t=1.0)
    sup.on_risk(risk_res.level, t=1.0)
    sup.on_hold(False, t=1.0)

    decision = sup.step(t=1.05)
    assert decision.linear <= child_rule.max_speed_mps

    state_str = f"{decision.state} {','.join(decision.reasons)}".strip()
    prof_info = ProfileInfo(
        name=mgr.active_name,
        roles={
            r: (rule.max_speed_mps, rule.reaction_distance_m)
            for r, rule in mgr.active_profile.roles.items()
        },
    )
    exp = explain(
        state_str,
        risk=RiskInfo(
            level=risk_res.level,
            score=risk_res.risk_score,
            dominant_track=risk_res.dominant_track_id,
            min_distance_m=risk_res.min_distance_m,
            ttc_s=risk_res.time_to_collision_s,
        ),
        dominant_role=3,
        profile=prof_info,
    )
    assert exp.reason_code in ('CHILD_IN_PATH', 'HIGH_TTC_RISK', 'PERSON_TOO_CLOSE', 'ELEVATED_RISK')
    assert 7 in exp.related_track_ids


def test_human_aware_yield_triggers_safety_hold_and_explanation() -> None:
    pol = HumanAwarePolicy()
    # Child directly in path inside safety margin -> policy yields
    ha = pol.step([Person(track_id=12, x=0.9, y=0.0, role=3)], RobotPose(0.0, 0.0, 0.0), t=1.0, v=0.3)
    assert ha.action == 'YIELD'

    sup = SafetySupervisor(hold=HoldInput(enabled=True))
    sup.on_scan([(5.0, 0.0)], t=1.0)
    sup.on_cmd(0.5, 0.0, t=1.0)
    sup.on_hold(True, t=1.0)

    d = sup.step(t=1.05)
    assert d.is_stop and 'nav_yield' in d.reasons

    state_str = f"{d.state} {','.join(d.reasons)}"
    exp = explain(state_str, risk=RiskInfo(level=3, score=0.75, dominant_track=12, min_distance_m=0.65),
                  dominant_role=3)
    assert exp.reason_code in ('YIELD_TO_CHILD', 'YIELD_TO_PERSON')
    assert exp.speed_limit_mps == 0.0


def test_rl_env_respects_safety_layer_stop_and_speed_cap() -> None:
    layout = WarehouseLayout(
        name='tight_stop',
        bounds=(-2.0, 4.0, -2.0, 2.0),
        obstacles=_wall_boxes(-2.0, 4.0, -2.0, 2.0) + [
            OrientedBox('close_wall', 0.43, 0.0, 0.0, 0.2, 1.5),
        ],
        start=(0.0, 0.0, 0.0),
        goal=(3.0, 0.0),
    )
    env = WarehouseNavEnv(
        config=EnvConfig(use_safety_layer=True, max_steps=10),
        custom_layouts=[layout],
    )
    env.reset(seed=0)
    # Obstacle is within footprint + 5 cm proximity stop -> safety_layer stops motion
    _, _, _, _, info = env.step([1.0, 0.0])
    assert info['safety_limited'] is True
    assert info['executed_v'] == 0.0
    assert info['executed_w'] == 0.0
