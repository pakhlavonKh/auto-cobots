"""Pure (ROS-independent) evaluation logic for the vertical-slice health check."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple


@dataclass(frozen=True)
class TopicRequirement:
    name: str
    type: str
    min_rate_hz: float = 0.0  # 0 -> only existence and type are checked


@dataclass
class CheckResult:
    name: str
    passed: bool
    detail: str

    def as_dict(self) -> Dict[str, object]:
        return {'name': self.name, 'passed': self.passed, 'detail': self.detail}


@dataclass
class Requirements:
    topics: List[TopicRequirement] = field(default_factory=list)
    transforms: List[Tuple[str, str]] = field(default_factory=list)


def parse_requirements(raw: dict) -> Requirements:
    if not isinstance(raw, dict):
        raise ValueError('requirements must be a mapping')
    topics = []
    for name, spec in (raw.get('topics') or {}).items():
        if 'type' not in spec:
            raise ValueError(f'topic {name} has no type')
        topics.append(TopicRequirement(name=name, type=spec['type'],
                                       min_rate_hz=float(spec.get('min_rate_hz', 0.0))))
    transforms = []
    for pair in raw.get('transforms') or []:
        if len(pair) != 2:
            raise ValueError(f'transform entry must be [parent, child], got {pair!r}')
        transforms.append((str(pair[0]), str(pair[1])))
    return Requirements(topics=topics, transforms=transforms)


def evaluate_topic(req: TopicRequirement,
                   observed_types: Optional[Sequence[str]],
                   message_count: int,
                   duration_s: float) -> CheckResult:
    label = f'topic {req.name}'
    if not observed_types:
        return CheckResult(label, False, 'not present in the ROS graph')
    if req.type not in observed_types:
        return CheckResult(label, False,
                           f'type mismatch: expected {req.type}, found {list(observed_types)}')
    if req.min_rate_hz <= 0.0:
        return CheckResult(label, True, f'present, type {req.type}')
    rate = message_count / duration_s if duration_s > 0 else 0.0
    passed = rate >= req.min_rate_hz
    return CheckResult(label, passed,
                       f'{message_count} msgs in {duration_s:.1f}s = {rate:.2f} Hz '
                       f'(min {req.min_rate_hz:.2f} Hz)')


def evaluate_transform(parent: str, child: str, available: bool, error: str = '') -> CheckResult:
    label = f'tf {parent} -> {child}'
    return CheckResult(label, available, 'ok' if available else (error or 'unavailable'))


def summarize(results: Iterable[CheckResult]) -> Tuple[bool, str]:
    results = list(results)
    lines = []
    for r in results:
        lines.append(f"[{'PASS' if r.passed else 'FAIL'}] {r.name}: {r.detail}")
    ok = all(r.passed for r in results) and bool(results)
    lines.append(f"RESULT: {'PASS' if ok else 'FAIL'} "
                 f'({sum(r.passed for r in results)}/{len(results)} checks passed)')
    return ok, '\n'.join(lines)
