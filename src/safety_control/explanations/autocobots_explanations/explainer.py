"""Deterministic rules that turn safety decisions into SafetyExplanation content (issue #49).

Pure Python, no ROS: same inputs always give the same explanation.

Inputs (latest of each, stale ones are dropped by the caller):
  * safety layer state (#47): "<STATE> <reason>,<reason>" from /safety/state,
    STATE in OK / LIMITED / STOP / FAULT / ESTOP
  * risk assessment (#45): level, score, dominant track, distance, time to collision
  * role of the dominant track (#33) and the active behavior profile (#46)
  * human-aware navigation state (#48): "CLEAR" or "SLOW|YIELD cap=.. track=.. role=..
    clearance=.. reason=.." from /navigation/human_aware_state

Priority follows the safety layer: ESTOP > FAULT > STOP > LIMITED > OK. Within a state the
most safety-relevant reason wins (e.g. a child in the path is named before a low TTC).
"""

from __future__ import annotations

import os
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import yaml

# SafetyExplanation.action
CONTINUE, SLOW_DOWN, YIELD, REROUTE, STOP, EMERGENCY_STOP = range(6)
ACTION_NAMES = ('CONTINUE', 'SLOW_DOWN', 'YIELD', 'REROUTE', 'STOP', 'EMERGENCY_STOP')
ROLE_NAMES = {0: 'unknown', 1: 'worker', 2: 'visitor', 3: 'child'}
LEVEL_NAMES = ('NONE', 'LOW', 'MEDIUM', 'HIGH', 'CRITICAL')
UNCHANGED = -1.0     # speed_limit_mps when no cap applies

# Every reason code this module can emit (tests and dashboards rely on this list).
REASON_CODES = (
    'NOMINAL',
    'ESTOP_OPERATOR',
    'ESTOP_LIDAR_PROXIMITY',
    'SENSOR_TIMEOUT_LIDAR',
    'RISK_NODE_TIMEOUT',
    'HEARTBEAT_TIMEOUT',
    'COMMAND_TIMEOUT',
    'CHILD_IN_PATH',
    'HIGH_TTC_RISK',
    'PERSON_TOO_CLOSE',
    'ELEVATED_RISK',
    'OBSTACLE_AHEAD',
    'ROTATION_CLEARANCE',
    'SAFETY_STOP',
    'YIELD_TO_CHILD',
    'YIELD_TO_PERSON',
    'HUMAN_NEARBY',
    'HUMAN_AWARE_TIMEOUT',
)


HUMAN_AWARE_ACTIONS = ('CLEAR', 'SLOW', 'YIELD')


@dataclass(frozen=True)
class NavState:
    """Parsed /navigation/human_aware_state (issue #48)."""
    action: str = 'CLEAR'             # CLEAR, SLOW, YIELD
    cap: float = -1.0
    track: Optional[int] = None
    role: str = 'unknown'
    clearance: float = float('inf')
    reason: str = ''


def parse_nav_state(text: Optional[str]) -> Optional[NavState]:
    if not text:
        return None
    parts = text.split()
    action = parts[0].upper()
    if action not in HUMAN_AWARE_ACTIONS:
        return None
    kv = dict(p.split('=', 1) for p in parts[1:] if '=' in p)
    try:
        track = int(kv['track']) if kv.get('track', 'None') not in ('None', '') else None
        return NavState(action, float(kv.get('cap', -1.0)), track, kv.get('role', 'unknown'),
                        float(kv.get('clearance', 'inf')), kv.get('reason', ''))
    except ValueError:
        return NavState(action)


def _nav_person(nav: NavState) -> str:
    who = nav.role if nav.role in ('worker', 'visitor', 'child') else 'person of unknown role'
    s = f'a {who}'
    if nav.track is not None:
        s += f' (track {nav.track})'
    if nav.clearance != float('inf'):
        s += f' {max(nav.clearance, 0.0):.1f} m from the robot'
    return s


@dataclass(frozen=True)
class RiskInfo:
    level: int
    score: float
    dominant_track: Optional[int] = None
    min_distance_m: float = float('inf')
    ttc_s: float = -1.0                  # negative: no collision predicted


@dataclass(frozen=True)
class ProfileInfo:
    name: str = 'default'
    # role name -> (max_speed_mps, reaction_distance_m)
    roles: Dict[str, Tuple[float, float]] = field(default_factory=dict)


@dataclass(frozen=True)
class ExplainerConfig:
    ttc_warn_s: float = 3.0
    # risk level -> speed cap of the safety layer (mirrors safety_layer.yaml risk_level_speed)
    risk_level_speed: Tuple[float, ...] = (100.0, 100.0, 0.5, 0.25)
    risk_stop_level: int = 4


@dataclass(frozen=True)
class Explanation:
    action: int
    speed_limit_mps: float
    risk_score: float
    reason_code: str
    text: str
    related_track_ids: Tuple[int, ...] = ()

    @property
    def key(self) -> tuple:
        """Identity of the decision; a new message is published when it changes."""
        return (self.action, self.reason_code, round(self.speed_limit_mps, 3),
                self.related_track_ids)


def parse_state(text: str) -> Tuple[str, List[str]]:
    """'/safety/state' payload -> (STATE, [reasons]). Unparsable text counts as FAULT."""
    parts = (text or '').strip().split(None, 1)
    if not parts:
        return 'FAULT', ['empty_state']
    state = parts[0].upper()
    if state not in ('OK', 'LIMITED', 'STOP', 'FAULT', 'ESTOP'):
        return 'FAULT', [f'unknown_state:{parts[0]}']
    reasons = [r for r in parts[1].split(',') if r] if len(parts) > 1 else []
    return state, reasons


def _fmt_speed(v: float) -> str:
    return f'{v:.2f} m/s'


def _risk_level_of(reasons: Sequence[str]) -> Optional[int]:
    for r in reasons:
        if r.startswith('risk_level_'):
            try:
                return int(r[len('risk_level_'):])
            except ValueError:
                return None
    return None


def _person_phrase(risk: Optional[RiskInfo], role: Optional[int]) -> str:
    who = ROLE_NAMES.get(role, 'person') if role is not None else 'person'
    if who == 'unknown':
        who = 'person of unknown role'
    s = f'a {who}' if not who[0] in 'aeiou' else f'an {who}'
    if risk is not None and risk.dominant_track is not None:
        s += f' (track {risk.dominant_track})'
    if risk is not None and risk.min_distance_m != float('inf'):
        s += f' {risk.min_distance_m:.1f} m away'
    return s


def _risk_reason(risk: Optional[RiskInfo], role: Optional[int], profile: ProfileInfo,
                 cfg: ExplainerConfig) -> Tuple[str, str]:
    """(reason_code, clause) for a risk-driven slowdown or stop."""
    person = _person_phrase(risk, role)
    if role == 3:
        return 'CHILD_IN_PATH', f'{person[0].upper()}{person[1:]} is near the robot\'s path'
    if risk is not None and 0.0 <= risk.ttc_s < cfg.ttc_warn_s:
        return 'HIGH_TTC_RISK', (f'predicted collision with {person} in {risk.ttc_s:.1f} s '
                                 f'(threshold {cfg.ttc_warn_s:.1f} s)')
    role_name = ROLE_NAMES.get(role, 'unknown') if role is not None else 'unknown'
    reaction = profile.roles.get(role_name, (None, None))[1]
    if risk is not None and reaction is not None and risk.min_distance_m < reaction:
        return 'PERSON_TOO_CLOSE', (f'{person} is inside the {reaction:.1f} m reaction distance '
                                    f'for a {role_name} in profile \'{profile.name}\'')
    level = LEVEL_NAMES[risk.level] if risk is not None and 0 <= risk.level <= 4 else '?'
    return 'ELEVATED_RISK', f'collision risk is {level} because of {person}'


def explain(state_text: str, risk: Optional[RiskInfo] = None, dominant_role: Optional[int] = None,
            profile: ProfileInfo = ProfileInfo(), cfg: ExplainerConfig = ExplainerConfig(),
            nav: Optional[NavState] = None) -> Explanation:
    state, reasons = parse_state(state_text)
    score = float(risk.score) if risk is not None else 0.0
    tracks = (int(risk.dominant_track),) if risk is not None and risk.dominant_track is not None \
        else ()

    if state == 'ESTOP':
        return Explanation(EMERGENCY_STOP, 0.0, score, 'ESTOP_OPERATOR',
                           'Emergency stop: the operator e-stop is pressed. Release it and call '
                           '/safety/reset to continue.')

    if state == 'FAULT':
        if any(r == 'scan_timeout' for r in reasons):
            code, why = 'SENSOR_TIMEOUT_LIDAR', 'no LiDAR scan received'
        elif any(r == 'risk_timeout' for r in reasons):
            code, why = 'RISK_NODE_TIMEOUT', 'the collision-risk estimator stopped publishing'
        elif any(r == 'hold_timeout' for r in reasons):
            code, why = 'HUMAN_AWARE_TIMEOUT', 'the human-aware navigation stopped publishing'
        elif any(r.startswith('heartbeat_timeout') for r in reasons):
            topic = next(r for r in reasons if r.startswith('heartbeat_timeout')).split(':', 1)[-1]
            code, why = 'HEARTBEAT_TIMEOUT', f'no message on {topic}'
        else:
            code, why = 'HEARTBEAT_TIMEOUT', 'a monitored input is missing (' + \
                (','.join(reasons) or 'unknown') + ')'
        return Explanation(STOP, 0.0, score, code,
                           f'Stopped: {why}. Motion resumes automatically when it returns.')

    if state == 'STOP':
        if 'proximity_stop' in reasons:
            return Explanation(EMERGENCY_STOP, 0.0, score, 'ESTOP_LIDAR_PROXIMITY',
                               'Protective stop: an object is within 5 cm of the robot body '
                               '(LiDAR). Motion resumes 0.5 s after it is clear.', tracks)
        lvl = _risk_level_of(reasons)
        if lvl is not None:
            code, clause = _risk_reason(risk, dominant_role, profile, cfg)
            return Explanation(STOP, 0.0, score, code,
                               f'Stopped: {clause}; risk level {LEVEL_NAMES[min(lvl, 4)]}.',
                               tracks)
        if 'nav_yield' in reasons:
            nav_tracks = (nav.track,) if nav is not None and nav.track is not None else ()
            child = nav is not None and nav.role == 'child'
            who = _nav_person(nav) if nav is not None else 'a person'
            why = ('is predicted to come too close' if nav is not None
                   and nav.reason.startswith('predicted') else 'is inside the safety margin')
            return Explanation(YIELD, 0.0, score, 'YIELD_TO_CHILD' if child else 'YIELD_TO_PERSON',
                               f'Yielding: {who} {why} for their role in profile '
                               f"'{profile.name}'. Waiting until they have passed.", nav_tracks)
        if 'cmd_timeout' in reasons:
            return Explanation(STOP, 0.0, score, 'COMMAND_TIMEOUT',
                               'Stopped: no valid velocity command from navigation (idle, '
                               'stalled or non-finite).')
        return Explanation(STOP, 0.0, score, 'SAFETY_STOP',
                           'Stopped by the safety layer (' + (','.join(reasons) or '-') + ').',
                           tracks)

    if state == 'LIMITED':
        lvl = _risk_level_of(reasons)
        if lvl is not None:
            cap = cfg.risk_level_speed[lvl] if 0 <= lvl < len(cfg.risk_level_speed) else 0.0
            code, clause = _risk_reason(risk, dominant_role, profile, cfg)
            return Explanation(SLOW_DOWN, cap, score, code,
                               f'Slowing to {_fmt_speed(cap)}: {clause}.', tracks)
        if 'speed_separation' in reasons:
            return Explanation(SLOW_DOWN, UNCHANGED, score, 'OBSTACLE_AHEAD',
                               'Slowing down: an obstacle is in the travel corridor, speed is '
                               'limited to what can stop before it.')
        if 'rotation_sweep' in reasons:
            return Explanation(SLOW_DOWN, UNCHANGED, score, 'ROTATION_CLEARANCE',
                               'Turning slowly: an object is close to the robot\'s turning '
                               'circle.')
        # only the absolute speed caps were hit: normal operation

    if nav is not None and nav.action == 'SLOW' and nav.cap >= 0.0:
        return Explanation(SLOW_DOWN, nav.cap, score, 'HUMAN_NEARBY',
                           f'Slowing to {_fmt_speed(nav.cap)}: {_nav_person(nav)} is within the '
                           f"reaction distance for their role in profile '{profile.name}'.",
                           (nav.track,) if nav.track is not None else ())
    return Explanation(CONTINUE, UNCHANGED, score, 'NOMINAL', 'Normal operation.')


def load_profiles(path: str) -> Dict[str, ProfileInfo]:
    """{profile name: ProfileInfo} from behavior_profiles.yaml; {} if unavailable."""
    if not path or not os.path.isfile(path):
        return {}
    with open(path, encoding='utf-8') as fh:
        raw = yaml.safe_load(fh) or {}
    out = {}
    for name, body in (raw.get('profiles') or {}).items():
        roles = {str(r).lower(): (float(c['max_speed_mps']), float(c['reaction_distance_m']))
                 for r, c in (body.get('roles') or {}).items()}
        out[str(name)] = ProfileInfo(str(name), roles)
    return out


def profile_name_from(text: Optional[str]) -> Optional[str]:
    """Profile name from /safety/active_profile: JSON {"active_profile": ...} (#46) or a name."""
    import json
    text = (text or '').strip()
    if not text:
        return None
    try:
        data = json.loads(text)
    except ValueError:
        return text
    if isinstance(data, dict):
        return str(data.get('active_profile') or data.get('name') or '') or None
    return None


def text_line(e: Explanation) -> str:
    """One-line audit-log form: ACTION [CODE] speed text."""
    speed = '-' if e.speed_limit_mps < 0 else _fmt_speed(e.speed_limit_mps)
    return f'{ACTION_NAMES[e.action]} [{e.reason_code}] {speed} risk={e.risk_score:.2f}: {e.text}'
