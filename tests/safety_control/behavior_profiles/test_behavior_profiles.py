"""Unit tests for autocobots_behavior_profiles (AC-46)."""

from __future__ import annotations

from pathlib import Path

import pytest

from autocobots_behavior_profiles.profiles import BehaviorProfileManager


def test_default_margins_match_safety_spec(repo_root: str) -> None:
    root = Path(repo_root)
    top_yaml = root / 'config/behavior_profiles.yaml'
    pkg_yaml = root / 'src/safety_control/behavior_profiles/config/behavior_profiles.yaml'
    assert top_yaml.is_file()
    assert pkg_yaml.is_file()

    mgr = BehaviorProfileManager.from_yaml(top_yaml)
    assert mgr.active_name == 'default'
    assert mgr.rule_for_role(1).safety_margin_m == pytest.approx(0.50)  # worker
    assert mgr.rule_for_role(2).safety_margin_m == pytest.approx(0.70)  # visitor
    assert mgr.rule_for_role(3).safety_margin_m == pytest.approx(1.00)  # child
    assert mgr.rule_for_role(0).safety_margin_m == pytest.approx(1.00)  # unknown


def test_live_profile_switching_and_invalid_profile_rejection(repo_root: str) -> None:
    mgr = BehaviorProfileManager.from_yaml(Path(repo_root) / 'config/behavior_profiles.yaml')
    assert set(mgr.available_profiles) == {'default', 'cautious', 'child_zone'}

    default_child = mgr.rule_for_role('child')
    ok, msg = mgr.set_profile('child_zone')
    assert ok is True
    assert 'child_zone' in msg
    assert mgr.active_name == 'child_zone'

    cz_child = mgr.rule_for_role(3)
    assert cz_child.safety_margin_m > default_child.safety_margin_m
    assert cz_child.max_speed_mps < default_child.max_speed_mps

    # Invalid profile name must return success=False and keep active profile unchanged
    ok_bad, msg_bad = mgr.set_profile('nonexistent_mode')
    assert ok_bad is False
    assert 'Unknown behavior profile' in msg_bad
    assert mgr.active_name == 'child_zone'

    # Empty profile name also rejected cleanly
    ok_empty, _ = mgr.set_profile('   ')
    assert ok_empty is False
    assert mgr.active_name == 'child_zone'

    payload = mgr.to_dict()
    assert payload['active_profile'] == 'child_zone'
    assert 'child' in payload['roles']


@pytest.mark.parametrize('rel', ['config/behavior_profiles.yaml',
                                 'src/safety_control/behavior_profiles/config/behavior_profiles.yaml'])
def test_unknown_is_the_most_protective_role_in_every_profile(repo_root: str, rel: str) -> None:
    """#59 F1: a person whose role is uncertain gets the widest margin, the longest reaction
    distance and the lowest speed of all roles, in every profile."""
    import yaml
    profiles = yaml.safe_load((Path(repo_root) / rel).read_text())['profiles']
    for name, profile in profiles.items():
        roles = profile['roles']
        unknown = roles['unknown']
        assert unknown['max_speed_mps'] == min(r['max_speed_mps'] for r in roles.values()), name
        assert unknown['safety_margin_m'] == max(r['safety_margin_m'] for r in roles.values()), name
        assert unknown['reaction_distance_m'] == max(r['reaction_distance_m']
                                                     for r in roles.values()), name


def test_human_aware_defaults_match_the_default_profile(repo_root: str) -> None:
    import yaml
    from autocobots_human_aware.policy import DEFAULT_ROLES
    roles = yaml.safe_load((Path(repo_root) / 'config/behavior_profiles.yaml').read_text())[
        'profiles']['default']['roles']
    for role, rule in DEFAULT_ROLES.items():
        assert (rule.margin_m, rule.max_speed_mps, rule.reaction_m) == (
            roles[role]['safety_margin_m'], roles[role]['max_speed_mps'],
            roles[role]['reaction_distance_m']), role
