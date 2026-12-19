"""Safety supervisor: combines the envelope, operator e-stop latch and heartbeat watchdog.

Pure Python and clock-agnostic: every call takes the current time t (seconds) so the logic
can be unit-tested and replayed deterministically. The ROS node is a thin wrapper around it.

Decision priority (highest first):
  ESTOP  operator e-stop latched; only reset() with the button released clears it
  FAULT  a watched input (scan, heartbeats, risk when enabled) is missing or stale
  STOP   protective stop: something inside footprint + estop_margin, no fresh command,
         the risk node (#45) reports a level at or above RiskLimits.stop_level, or the
         human-aware navigation (#48) asks the robot to yield (HoldInput)
  LIMITED  command reduced by the speed / separation envelope or by the risk speed cap
  OK     command passed through unchanged
Every state except OK and LIMITED outputs exactly zero velocity.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

from .envelope import Clearance, EnvelopeConfig, Point, limit_velocity, measure_clearance

ESTOP, FAULT, STOP, LIMITED, OK = 'ESTOP', 'FAULT', 'STOP', 'LIMITED', 'OK'


@dataclass(frozen=True)
class WatchdogConfig:
    scan_timeout: float = 0.5        # s, five missed scans at 10 Hz
    cmd_timeout: float = 0.5         # s, upstream controller silent -> stop
    proximity_release_time: float = 0.5  # s, area must stay clear this long before moving again
    heartbeats: Dict[str, float] = field(default_factory=dict)  # topic -> timeout (s)

    def __post_init__(self):
        for name in ('scan_timeout', 'cmd_timeout'):
            if not getattr(self, name) > 0.0:
                raise ValueError(f'{name} must be > 0')
        if self.proximity_release_time < 0.0:
            raise ValueError('proximity_release_time must be >= 0')
        for topic, timeout in self.heartbeats.items():
            if not timeout > 0.0:
                raise ValueError(f'heartbeat timeout for {topic} must be > 0')


@dataclass(frozen=True)
class RiskLimits:
    """Speed caps from the collision-risk node (issue #45, RiskAssessment.level).

    The risk level can only make the command slower, never faster, and a missing or stale
    risk message is a FAULT: the layer does not trust an upstream estimate it cannot see.
    The caps are fixed numbers; no learned model runs inside the safety layer.
    """
    enabled: bool = False
    timeout: float = 0.5                     # s (risk node publishes at 10 Hz)
    stop_level: int = 4                      # LEVEL_CRITICAL -> protective stop
    level_speed: Tuple[float, ...] = (math.inf, math.inf, 0.5, 0.25)  # cap for levels 0..3, m/s

    def __post_init__(self):
        if not self.timeout > 0.0:
            raise ValueError('risk timeout must be > 0')
        if not 1 <= self.stop_level <= 4:
            raise ValueError('risk stop_level must be in 1..4')
        if len(self.level_speed) < self.stop_level:
            raise ValueError('risk level_speed needs a cap for every level below stop_level')
        if any(not c >= 0.0 for c in self.level_speed):
            raise ValueError('risk speed caps must be >= 0')

    def cap(self, level: int) -> float:
        if level >= self.stop_level:
            return 0.0
        return self.level_speed[max(0, level)]


@dataclass(frozen=True)
class HoldInput:
    """Yield request from the human-aware navigation (issue #48, std_msgs/Bool).

    True holds the robot (STOP 'nav_yield'). Like the risk input it can only stop the robot,
    never make it faster, and when enabled a silent publisher is a FAULT ('hold_timeout').
    """
    enabled: bool = False
    timeout: float = 0.5

    def __post_init__(self):
        if not self.timeout > 0.0:
            raise ValueError('hold timeout must be > 0')


@dataclass(frozen=True)
class Decision:
    linear: float
    angular: float
    state: str
    reasons: Tuple[str, ...]

    @property
    def is_stop(self) -> bool:
        return self.linear == 0.0 and self.angular == 0.0


class SafetySupervisor:
    def __init__(self, envelope: EnvelopeConfig = EnvelopeConfig(),
                 watchdog: WatchdogConfig = WatchdogConfig(),
                 risk: RiskLimits = RiskLimits(),
                 hold: HoldInput = HoldInput()):
        self.env = envelope
        self.wd = watchdog
        self.risk = risk
        self.hold = hold
        self._held = False
        self._hold_t: Optional[float] = None
        self._risk_level: Optional[int] = None
        self._risk_t: Optional[float] = None
        self._clearance: Optional[Clearance] = None
        self._scan_t: Optional[float] = None
        self._last_hit_t: Optional[float] = None
        self._cmd: Optional[Tuple[float, float]] = None
        self._cmd_t: Optional[float] = None
        self._heartbeat_t: Dict[str, Optional[float]] = {k: None for k in watchdog.heartbeats}
        self._estop_latched = False
        self._estop_pressed = False

    # ---- inputs -------------------------------------------------------------------------
    def on_scan(self, points: Sequence[Point], t: float) -> None:
        self._clearance = measure_clearance(points, self.env)
        self._scan_t = t
        if self._clearance.proximity_hit:
            self._last_hit_t = t

    def on_cmd(self, linear: float, angular: float, t: float) -> bool:
        """Store an upstream command. Non-finite values are rejected (treated as no command)."""
        if not (math.isfinite(linear) and math.isfinite(angular)):
            self._cmd, self._cmd_t = None, None
            return False
        self._cmd, self._cmd_t = (float(linear), float(angular)), t
        return True

    def on_heartbeat(self, topic: str, t: float) -> None:
        if topic in self._heartbeat_t:
            self._heartbeat_t[topic] = t

    def on_risk(self, level: int, t: float) -> None:
        """RiskAssessment.level from the risk node. Unknown levels count as the worst."""
        level = int(level)
        self._risk_level = level if 0 <= level <= 4 else 4
        self._risk_t = t

    def on_hold(self, held: bool, t: float) -> None:
        """Yield request of the human-aware navigation (#48)."""
        self._held = bool(held)
        self._hold_t = t

    def on_estop(self, pressed: bool, t: float) -> None:
        self._estop_pressed = bool(pressed)
        if pressed:
            self._estop_latched = True

    def reset(self, t: float) -> Tuple[bool, str]:
        """Operator reset. Refused while the e-stop button is still pressed."""
        if self._estop_pressed:
            return False, 'e-stop still pressed; release it before reset'
        if not self._estop_latched:
            return True, 'nothing to reset'
        self._estop_latched = False
        return True, 'e-stop latch cleared'

    @property
    def estop_latched(self) -> bool:
        return self._estop_latched

    # ---- decision -----------------------------------------------------------------------
    def _faults(self, t: float) -> List[str]:
        faults = []
        if self._scan_t is None or t - self._scan_t > self.wd.scan_timeout:
            faults.append('scan_timeout')
        for topic, last in self._heartbeat_t.items():
            if last is None or t - last > self.wd.heartbeats[topic]:
                faults.append(f'heartbeat_timeout:{topic}')
        if self.risk.enabled and (self._risk_t is None or t - self._risk_t > self.risk.timeout):
            faults.append('risk_timeout')
        if self.hold.enabled and (self._hold_t is None or t - self._hold_t > self.hold.timeout):
            faults.append('hold_timeout')
        return faults

    def step(self, t: float) -> Decision:
        if self._estop_latched:
            return Decision(0.0, 0.0, ESTOP, ('operator_estop',))
        faults = self._faults(t)
        if faults:
            return Decision(0.0, 0.0, FAULT, tuple(faults))
        if self._cmd is None or self._cmd_t is None or t - self._cmd_t > self.wd.cmd_timeout:
            return Decision(0.0, 0.0, STOP, ('cmd_timeout',))
        if self._last_hit_t is not None and t - self._last_hit_t < self.wd.proximity_release_time:
            return Decision(0.0, 0.0, STOP, ('proximity_stop',))

        if self.risk.enabled and self._risk_level >= self.risk.stop_level:
            return Decision(0.0, 0.0, STOP, (f'risk_level_{self._risk_level}',))
        if self.hold.enabled and self._held:
            return Decision(0.0, 0.0, STOP, ('nav_yield',))

        v, w = self._cmd
        v_out, w_out, reasons = limit_velocity(v, w, self._clearance, self.env)
        if 'proximity_stop' in reasons:
            return Decision(0.0, 0.0, STOP, tuple(reasons))
        if self.risk.enabled:
            cap = self.risk.cap(self._risk_level)
            if abs(v_out) > cap:
                v_out = math.copysign(cap, v_out)
                reasons.append(f'risk_level_{self._risk_level}')
        return Decision(v_out, w_out, LIMITED if reasons else OK, tuple(reasons))
