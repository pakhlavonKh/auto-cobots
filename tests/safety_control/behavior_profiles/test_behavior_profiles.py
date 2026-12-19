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
