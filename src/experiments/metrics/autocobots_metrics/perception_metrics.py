"""Perception evaluation metrics: CLEAR-MOT, IDF1 and role accuracy (issue #34). No ROS.

Input: a sequence of frames on the ground plane, all in one frame (world). Each frame holds
the ground-truth persons (id, x, y, role, ignore) and the hypotheses (track id, x, y, role).

CLEAR-MOT (Bernardin & Stiefelhagen 2008), per frame:
  1. keep last frame's GT->track correspondences that are still within ``threshold``;
  2. match the rest with the Hungarian method on distance, gated by ``threshold``;
  3. a GT matched to a different track than it was last matched to is an ID switch.
  MOTA = 1 - (FN + FP + IDSW) / GT,   MOTP = mean distance of matches [m].

IDF1 (Ristani et al. 2016): one global one-to-one assignment between GT ids and track ids
that maximises the number of frames in which the pair is within ``threshold``.
  IDF1 = 2 IDTP / (2 IDTP + IDFP + IDFN).

Don't-care GT (``ignore``: out of range or not in line of sight of the robot) is neither
required nor penalised: a hypothesis matched to it is dropped from that frame.

Roles: on every CLEAR-MOT match, the GT role is compared with the predicted role. UNKNOWN
is the classifier's conservative fallback and is reported separately (coverage), not as an
error. ``child_as_adult`` counts children labelled worker or visitor: the error that would
give a child a smaller safety envelope.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

ROLE_NAMES = {0: 'unknown', 1: 'worker', 2: 'visitor', 3: 'child'}
UNKNOWN, WORKER, VISITOR, CHILD = 0, 1, 2, 3


@dataclass
class GTObject:
    gid: int
    x: float
    y: float
    role: int = UNKNOWN
    ignore: bool = False


@dataclass
class Hypothesis:
    hid: int
    x: float
    y: float
    role: int = UNKNOWN


@dataclass
class Frame:
    t: float
    gts: List[GTObject]
    hyps: List[Hypothesis]


def _hungarian(cost: np.ndarray) -> List[Tuple[int, int]]:
    if cost.size == 0:
        return []
    from scipy.optimize import linear_sum_assignment
    r, c = linear_sum_assignment(cost)
    return list(zip(r.tolist(), c.tolist()))


def _dist(g: GTObject, h: Hypothesis) -> float:
    return math.hypot(g.x - h.x, g.y - h.y)


@dataclass
class MotResult:
    num_gt: int = 0
    tp: int = 0
    fp: int = 0
    fn: int = 0
    idsw: int = 0
    frag: int = 0
    dist_sum: float = 0.0
    idtp: int = 0
    idfp: int = 0
    idfn: int = 0
    frames: int = 0
    gt_ids: int = 0
    mostly_tracked: int = 0
    mostly_lost: int = 0
    role_confusion: Dict[Tuple[int, int], int] = field(default_factory=dict)

    @property
    def mota(self) -> float:
        return 1.0 - (self.fn + self.fp + self.idsw) / self.num_gt if self.num_gt else math.nan

    @property
    def motp(self) -> float:
        return self.dist_sum / self.tp if self.tp else math.nan

    @property
    def idf1(self) -> float:
        d = 2 * self.idtp + self.idfp + self.idfn
        return 2 * self.idtp / d if d else math.nan

    @property
    def recall(self) -> float:
        return self.tp / self.num_gt if self.num_gt else math.nan

    @property
    def precision(self) -> float:
        return self.tp / (self.tp + self.fp) if self.tp + self.fp else math.nan

    def role_summary(self) -> dict:
        conf = self.role_confusion
        total = sum(conf.values())
        known = {k: v for k, v in conf.items() if k[1] != UNKNOWN}
        n_known = sum(known.values())
        correct = sum(v for (g, p), v in known.items() if g == p)
        per_role = {}
        for g in (WORKER, VISITOR, CHILD):
            row = {p: conf.get((g, p), 0) for p in ROLE_NAMES}
            n = sum(row.values())
            n_k = n - row[UNKNOWN]
            per_role[ROLE_NAMES[g]] = {
                'n': n,
                'accuracy': row[g] / n_k if n_k else math.nan,   # among classified
                'recall': row[g] / n if n else math.nan,         # UNKNOWN counts as a miss
                'unknown_rate': row[UNKNOWN] / n if n else math.nan,
            }
        child_as_adult = conf.get((CHILD, WORKER), 0) + conf.get((CHILD, VISITOR), 0)
        n_child = sum(v for (g, _), v in conf.items() if g == CHILD)
        return {
            'matches': total,
            'coverage': n_known / total if total else math.nan,     # share not UNKNOWN
            'accuracy': correct / n_known if n_known else math.nan,
            'balanced_accuracy': float(np.nanmean([per_role[r]['accuracy'] for r in per_role]))
            if any(not math.isnan(per_role[r]['accuracy']) for r in per_role) else math.nan,
            'per_role': per_role,
            'child_as_adult': child_as_adult,
            'child_as_adult_rate': child_as_adult / n_child if n_child else math.nan,
            'confusion': {f'{ROLE_NAMES[g]}->{ROLE_NAMES[p]}': v for (g, p), v in sorted(conf.items())},
        }

    def summary(self) -> dict:
        return {
            'frames': self.frames, 'gt_objects': self.num_gt, 'gt_ids': self.gt_ids,
            'tp': self.tp, 'fp': self.fp, 'fn': self.fn, 'idsw': self.idsw, 'frag': self.frag,
            'mota': self.mota, 'motp_m': self.motp, 'idf1': self.idf1,
            'idtp': self.idtp, 'idfp': self.idfp, 'idfn': self.idfn,
            'recall': self.recall, 'precision': self.precision,
            'mostly_tracked': self.mostly_tracked, 'mostly_lost': self.mostly_lost,
            'roles': self.role_summary(),
        }


def evaluate(frames: Sequence[Frame], threshold: float = 1.0) -> MotResult:
    res = MotResult()
    last_match: Dict[int, int] = {}          # gid -> hid of the previous match
    tracked_before: Dict[int, bool] = {}     # gid -> was matched in its previous visible frame
    pair_hits: Dict[Tuple[int, int], int] = {}
    gt_count: Dict[int, int] = {}
    gt_hit: Dict[int, int] = {}
    n_hyp_counted = 0

    for fr in frames:
        res.frames += 1
        gts, hyps = fr.gts, fr.hyps
        hyp_idx = {h.hid: j for j, h in enumerate(hyps)}
        matched_g, matched_h = {}, {}
        # 1. keep previous correspondences
        for i, g in enumerate(gts):
            hid = last_match.get(g.gid)
            j = hyp_idx.get(hid) if hid is not None else None
            if j is not None and j not in matched_h and _dist(g, hyps[j]) <= threshold:
                matched_g[i], matched_h[j] = j, i
        # 2. Hungarian on the rest
        free_g = [i for i in range(len(gts)) if i not in matched_g]
        free_h = [j for j in range(len(hyps)) if j not in matched_h]
        if free_g and free_h:
            big = 1e6
            cost = np.array([[_dist(gts[i], hyps[j]) if _dist(gts[i], hyps[j]) <= threshold else big
                              for j in free_h] for i in free_g])
            for a, b in _hungarian(cost):
                if cost[a, b] < big:
                    matched_g[free_g[a]], matched_h[free_h[b]] = free_h[b], free_g[a]

        # 3. count; matches to ignored GT are dropped (neither TP nor FP)
        dropped_h = {j for i, j in matched_g.items() if gts[i].ignore}
        for i, g in enumerate(gts):
            if g.ignore:
                continue
            res.num_gt += 1
            gt_count[g.gid] = gt_count.get(g.gid, 0) + 1
            if i in matched_g:
                h = hyps[matched_g[i]]
                res.tp += 1
                res.dist_sum += _dist(g, h)
                gt_hit[g.gid] = gt_hit.get(g.gid, 0) + 1
                if g.gid in last_match and last_match[g.gid] != h.hid:
                    res.idsw += 1
                if g.gid in tracked_before and not tracked_before[g.gid]:
                    res.frag += 1
                last_match[g.gid] = h.hid
                tracked_before[g.gid] = True
                key = (int(g.role), int(h.role))
                res.role_confusion[key] = res.role_confusion.get(key, 0) + 1
            else:
                res.fn += 1
                if tracked_before.get(g.gid):
                    tracked_before[g.gid] = False
        res.fp += sum(1 for j in range(len(hyps)) if j not in matched_h)

        # IDF1 bookkeeping: all gt/hyp pairs within threshold this frame
        n_hyp_counted += len(hyps) - len(dropped_h)
        for g in gts:
            if g.ignore:
                continue
            for j, h in enumerate(hyps):
                if j in dropped_h:
                    continue
                if _dist(g, h) <= threshold:
                    pair_hits[(g.gid, h.hid)] = pair_hits.get((g.gid, h.hid), 0) + 1

    # IDF1: global assignment maximising co-occurring frames
    gids = sorted(gt_count)
    hids = sorted({h for _, h in pair_hits})
    if gids and hids:
        gi = {g: k for k, g in enumerate(gids)}
        hi = {h: k for k, h in enumerate(hids)}
        w = np.zeros((len(gids), len(hids)))
        for (g, h), n in pair_hits.items():
            if g in gi:
                w[gi[g], hi[h]] = n
        res.idtp = int(sum(w[a, b] for a, b in _hungarian(-w)))
    res.idfn = res.num_gt - res.idtp
    res.idfp = n_hyp_counted - res.idtp
    res.gt_ids = len(gids)
    for g in gids:
        ratio = gt_hit.get(g, 0) / gt_count[g]
        res.mostly_tracked += ratio >= 0.8
        res.mostly_lost += ratio < 0.2
    return res


# ---------------------------------------------------------------- 2D poses

def compose(a, b):
    """2D pose composition a (+) b, poses as (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


# ---------------------------------------------------------------- visibility

def line_of_sight(x0: float, y0: float, x1: float, y1: float, boxes) -> bool:
    """True if the 2D segment does not cross any of the (static) world boxes."""
    dx, dy = x1 - x0, y1 - y0
    for b in boxes:
        c, s = math.cos(-b.yaw), math.sin(-b.yaw)
        ox, oy = c * (x0 - b.x) - s * (y0 - b.y), s * (x0 - b.x) + c * (y0 - b.y)
        ddx, ddy = c * dx - s * dy, s * dx + c * dy
        t0, t1 = 0.0, 1.0
        hit = True
        for o, d, h in ((ox, ddx, b.size_x / 2), (oy, ddy, b.size_y / 2)):
            if abs(d) < 1e-12:
                if abs(o) > h:
                    hit = False
                    break
                continue
            a, bb = (-h - o) / d, (h - o) / d
            t0, t1 = max(t0, min(a, bb)), min(t1, max(a, bb))
            if t0 > t1:
                hit = False
                break
        if hit:
            return False
    return True


def mark_visibility(frames: Sequence[Frame], robot_xy: Sequence[Tuple[float, float]],
                    max_range: float, boxes=()) -> None:
    """Set ``ignore`` on GT objects farther than ``max_range`` or hidden by static boxes."""
    for fr, (rx, ry) in zip(frames, robot_xy):
        for g in fr.gts:
            far = math.hypot(g.x - rx, g.y - ry) > max_range
            g.ignore = g.ignore or far or not line_of_sight(rx, ry, g.x, g.y, boxes)


def to_markdown(results: Dict[str, dict], title: str = 'Perception evaluation') -> str:
    f = lambda v, d=3: 'n/a' if v is None or (isinstance(v, float) and math.isnan(v)) else f'{v:.{d}f}'
    lines = [f'# {title}', '',
             '| Run | Stream | Frames | GT | MOTA | MOTP [m] | IDF1 | Recall | Precision | IDSW | '
             'Frag | MT | ML |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for name, streams in results.items():
        for stream, s in streams.items():
            lines.append(f'| {name} | {stream} | {s["frames"]} | {s["gt_objects"]} | {f(s["mota"])} | '
                         f'{f(s["motp_m"])} | {f(s["idf1"])} | {f(s["recall"])} | {f(s["precision"])} | '
                         f'{s["idsw"]} | {s["frag"]} | {s["mostly_tracked"]}/{s["gt_ids"]} | '
                         f'{s["mostly_lost"]}/{s["gt_ids"]} |')
    lines += ['', '## Roles (on matched tracks)', '',
              '| Run | Stream | Matches | Coverage | Accuracy | Balanced acc. | worker acc. | '
              'visitor acc. | child acc. | child→adult |',
              '|---|---|---|---|---|---|---|---|---|---|']
    for name, streams in results.items():
        for stream, s in streams.items():
            r = s['roles']
            pr = r['per_role']
            lines.append(f'| {name} | {stream} | {r["matches"]} | {f(r["coverage"])} | '
                         f'{f(r["accuracy"])} | {f(r["balanced_accuracy"])} | '
                         f'{f(pr["worker"]["accuracy"])} | {f(pr["visitor"]["accuracy"])} | '
                         f'{f(pr["child"]["accuracy"])} | {r["child_as_adult"]} |')
    lines += ['', 'Coverage = share of matched tracks with a role other than UNKNOWN; accuracy is '
              'over those. child→adult = matches where a child was labelled worker or visitor.']
    return '\n'.join(lines) + '\n'
