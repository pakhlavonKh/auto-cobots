"""Build a training-ready pedestrian dataset from raw synthetic captures.

  build_person_dataset data/synthetic/person_dataset/<run> --output data/processed/person_dataset/<name>

Input: one or more directories containing capture runs (storage.py layout; searched
recursively for meta.json). Output:

  <output>/
    images/{train,val,test}/<uid>.png       colour images
    depth/{train,val,test}/<uid>.png        depth, uint16 mm (unless --no-depth)
    scan/{train,val,test}/<uid>.json        LiDAR scans (unless --no-scan)
    labels/{train,val,test}/<uid>.txt       YOLO: class cx cy w h (normalised, visible box)
    annotations/{train,val,test}.json       COCO detection + 3D / occlusion attributes
    data.yaml                               YOLO dataset description
    splits.json                             uid lists per split
    manifest.json                           inputs, parameters, counts (reproducibility)
    stats.md                                coverage tables per split

Splitting is deterministic (seeded) and done per GROUP, i.e. all frames taken from
one viewpoint stay in the same split, so near-identical frames never leak between
train and test. Groups are stratified by the role of the viewpoint's target person.
Whole scenarios can be held out for testing with --test-scenarios.

A person annotation is kept for training when its visible box is at least
--min-height-px tall, --min-visibility visible and within --max-distance; other
partly visible persons are written to COCO with iscrowd=1 / ignore=true (detectors
then neither reward nor penalise them) and left out of the YOLO labels. Persons
without any visible pixel are not annotated.
"""

from __future__ import annotations

import argparse
import glob
import hashlib
import json
import math
import os
import random
import shutil
import sys
from collections import Counter, defaultdict
from dataclasses import asdict, dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

from autocobots_dataset.storage import read_json, write_json

SPLITS = ('train', 'val', 'test')
ROLE_CLASSES = ('worker', 'visitor', 'child')
PERSON_CLASSES = ('person',)
DISTANCE_BINS = ((0.0, 2.0), (2.0, 4.0), (4.0, 6.0), (6.0, 8.0), (8.0, math.inf))
PASSIVE_GROUP_FRAMES = 10


@dataclass(frozen=True)
class BuildParams:
    seed: int = 0
    ratios: Tuple[float, float, float] = (0.7, 0.15, 0.15)
    test_scenarios: Tuple[str, ...] = ()
    min_height_px: float = 12.0
    min_visibility: float = 0.1
    max_distance: float = 10.0
    classes: str = 'roles'            # roles | person
    with_depth: bool = True
    with_scan: bool = True

    def validate(self) -> None:
        if len(self.ratios) != 3 or any(r < 0 for r in self.ratios) or sum(self.ratios) <= 0:
            raise ValueError('ratios must be three non-negative numbers with a positive sum')
        if self.classes not in ('roles', 'person'):
            raise ValueError("classes must be 'roles' or 'person'")
        if self.min_height_px < 0 or not 0.0 <= self.min_visibility <= 1.0:
            raise ValueError('invalid annotation filters')

    @property
    def class_names(self) -> Tuple[str, ...]:
        return ROLE_CLASSES if self.classes == 'roles' else PERSON_CLASSES


@dataclass
class Frame:
    uid: str
    run_dir: str
    run_id: str
    scenario: str
    group: str
    stratum: str
    record: dict
    split: str = ''


# ---------------------------------------------------------------- loading

def find_runs(inputs: Sequence[str]) -> List[str]:
    runs = set()
    for root in inputs:
        if os.path.isfile(os.path.join(root, 'meta.json')):
            runs.add(os.path.abspath(root))
        for meta in glob.glob(os.path.join(root, '**', 'meta.json'), recursive=True):
            runs.add(os.path.abspath(os.path.dirname(meta)))
    return sorted(r for r in runs if os.path.isdir(os.path.join(r, 'labels')))


def _run_id(run_dir: str, meta: dict) -> str:
    base = meta.get('run_id') or os.path.basename(os.path.normpath(run_dir))
    return ''.join(c if c.isalnum() or c in '-_' else '_' for c in str(base))


def load_frames(run_dirs: Sequence[str]) -> Tuple[List[Frame], List[dict]]:
    frames: List[Frame] = []
    sources = []
    used_ids = set()
    for run_dir in run_dirs:
        meta = read_json(os.path.join(run_dir, 'meta.json'))
        run_id = _run_id(run_dir, meta)
        if run_id in used_ids:
            digest = hashlib.sha1(run_dir.encode()).hexdigest()[:6]
            run_id = f'{run_id}_{digest}'
        used_ids.add(run_id)
        scenario = str(meta.get('scenario', 'unknown'))
        roles = meta.get('target_roles', {})
        files = sorted(glob.glob(os.path.join(run_dir, 'labels', '*.json')))
        for path in files:
            rec = read_json(path)
            vp = rec.get('viewpoint')
            if vp is not None:
                group = f'{run_id}/vp{int(vp["index"]):05d}'
                stratum = roles.get(vp.get('target', ''), 'unknown')
            else:
                index = int(rec.get('index', len(frames)))
                group = f'{run_id}/seq{index // PASSIVE_GROUP_FRAMES:05d}'
                stratum = 'passive'
            frames.append(Frame(uid=f'{run_id}_{rec["frame"]}', run_dir=run_dir, run_id=run_id,
                                scenario=scenario, group=group, stratum=stratum, record=rec))
        sources.append({'run_dir': run_dir, 'run_id': run_id, 'scenario': scenario,
                        'seed': meta.get('seed'), 'frames': len(files)})
    return frames, sources


# ---------------------------------------------------------------- splitting

def _allocate(n: int, ratios: Sequence[float]) -> List[int]:
    """Largest-remainder allocation of n items to len(ratios) bins."""
    total = float(sum(ratios))
    exact = [n * r / total for r in ratios]
    counts = [int(math.floor(e)) for e in exact]
    order = sorted(range(len(ratios)), key=lambda i: (-(exact[i] - counts[i]), i))
    for i in order[:n - sum(counts)]:
        counts[i] += 1
    return counts


def assign_splits(frames: Sequence[Frame], params: BuildParams) -> Dict[str, str]:
    """group -> split (deterministic for a given seed and set of groups)."""
    held_out = set(params.test_scenarios)
    group_info: Dict[str, Tuple[str, str]] = {}
    for f in frames:
        group_info.setdefault(f.group, (f.stratum, f.scenario))
    result: Dict[str, str] = {}
    strata: Dict[str, List[str]] = defaultdict(list)
    for group, (stratum, scenario) in group_info.items():
        if scenario in held_out:
            result[group] = 'test'
        else:
            strata[stratum].append(group)
    ratios = params.ratios
    if held_out:
        # the test split is the held-out scenarios; split the rest into train/val
        ratios = (ratios[0], ratios[1], 0.0)
    for stratum in sorted(strata):
        groups = sorted(strata[stratum])
        random.Random(f'{params.seed}:{stratum}').shuffle(groups)
        counts = _allocate(len(groups), ratios)
        i = 0
        for split, count in zip(SPLITS, counts):
            for g in groups[i:i + count]:
                result[g] = split
            i += count
    return result


# ---------------------------------------------------------------- annotations

def distance_bin(d: float) -> str:
    for lo, hi in DISTANCE_BINS:
        if lo <= d < hi:
            return f'{lo:g}-{hi:g}m' if math.isfinite(hi) else f'>{lo:g}m'
    return 'unknown'


def keep_person(person: dict, params: BuildParams) -> bool:
    box = person.get('bbox_visible')
    if not box or person.get('role') not in ROLE_CLASSES:
        return False
    return ((box[3] - box[1]) >= params.min_height_px
            and person.get('visibility', 0.0) >= params.min_visibility
            and person.get('distance', math.inf) <= params.max_distance)


def class_id(person: dict, params: BuildParams) -> int:
    if params.classes == 'person':
        return 0
    return ROLE_CLASSES.index(person['role'])


def yolo_line(person: dict, width: int, height: int, params: BuildParams) -> str:
    x0, y0, x1, y1 = person['bbox_visible']
    cx, cy = (x0 + x1) / 2.0 / width, (y0 + y1) / 2.0 / height
    w, h = (x1 - x0) / width, (y1 - y0) / height
    return f'{class_id(person, params)} {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}'


def coco_annotation(ann_id: int, image_id: int, person: dict, keep: bool,
                    params: BuildParams) -> dict:
    box = person.get('bbox_visible') or person.get('bbox') or [0.0, 0.0, 0.0, 0.0]
    w, h = box[2] - box[0], box[3] - box[1]
    amodal = person.get('bbox')
    attrs = {k: person.get(k) for k in (
        'track_id', 'name', 'role', 'visibility', 'truncation', 'occlusion_level',
        'depth_verified', 'distance', 'depth', 'view_angle', 'view', 'speed', 'lidar_points',
        'box3d_world', 'box3d_camera', 'box3d_base') if k in person}
    return {
        'id': ann_id,
        'image_id': image_id,
        'category_id': class_id(person, params) + 1,
        'bbox': [round(box[0], 2), round(box[1], 2), round(w, 2), round(h, 2)],
        'area': round(w * h, 2),
        'iscrowd': 0 if keep else 1,
        'ignore': not keep,
        'bbox_amodal': ([amodal[0], amodal[1], round(amodal[2] - amodal[0], 2),
                         round(amodal[3] - amodal[1], 2)] if amodal else None),
        'attributes': attrs,
    }


# ---------------------------------------------------------------- statistics

@dataclass
class SplitStats:
    frames: int = 0
    groups: int = 0
    negatives: int = 0
    persons: int = 0
    ignored: int = 0
    by_role: Counter = field(default_factory=Counter)
    by_distance: Counter = field(default_factory=Counter)
    by_occlusion: Counter = field(default_factory=Counter)
    by_view: Counter = field(default_factory=Counter)
    by_scenario: Counter = field(default_factory=Counter)

    def as_dict(self) -> dict:
        # not dataclasses.asdict: it rebuilds Counters from (key, value) pairs
        return {k: dict(sorted(v.items())) if isinstance(v, Counter) else v
                for k, v in vars(self).items()}


OCCLUSION_NAMES = {0: 'none', 1: 'partial', 2: 'heavy'}


def format_stats(stats: Dict[str, SplitStats], class_names: Sequence[str]) -> str:
    lines = ['# Synthetic pedestrian dataset statistics', '',
             'Counts are kept annotations (see manifest.json for the filters); '
             '"ignored" persons are present in COCO with iscrowd=1.', '']
    header = '| | ' + ' | '.join(SPLITS) + ' |'
    sep = '|---|' + '---|' * len(SPLITS)

    def row(name, fn):
        return f'| {name} | ' + ' | '.join(str(fn(stats[s])) for s in SPLITS) + ' |'

    lines += [header, sep,
              row('frames', lambda s: s.frames), row('viewpoint groups', lambda s: s.groups),
              row('frames without persons', lambda s: s.negatives),
              row('persons (kept)', lambda s: s.persons), row('persons (ignored)', lambda s: s.ignored)]
    for title, attr, keys in (
            ('role', 'by_role', list(ROLE_CLASSES)),
            ('distance', 'by_distance', [distance_bin(lo) for lo, _ in DISTANCE_BINS]),
            ('occlusion', 'by_occlusion', list(OCCLUSION_NAMES.values())),
            ('view', 'by_view', ['front', 'side', 'back'])):
        for k in keys:
            lines.append(row(f'{title}: {k}', lambda s, a=attr, k=k: getattr(s, a).get(k, 0)))
    scenarios = sorted({k for s in stats.values() for k in s.by_scenario})
    for sc in scenarios:
        lines.append(row(f'scenario: {sc} (frames)', lambda s, sc=sc: s.by_scenario.get(sc, 0)))
    lines += ['', f'Classes: {", ".join(class_names)}', '']
    return '\n'.join(lines)


# ---------------------------------------------------------------- build

def build(inputs: Sequence[str], output: str, params: BuildParams,
          splits_file: Optional[str] = None, overwrite: bool = False) -> dict:
    params.validate()
    run_dirs = find_runs(inputs)
    if not run_dirs:
        raise FileNotFoundError(f'no capture runs (meta.json + labels/) under {list(inputs)}')
    frames, sources = load_frames(run_dirs)
    if not frames:
        raise FileNotFoundError('capture runs contain no frames')
    if os.path.exists(output):
        if not overwrite and os.listdir(output):
            raise FileExistsError(f'{output} exists and is not empty (use --overwrite)')
        shutil.rmtree(output)
    group_split = assign_splits(frames, params)
    for f in frames:
        f.split = group_split[f.group]

    for split in SPLITS:
        for sub in ('images', 'labels') + (('depth',) if params.with_depth else ()) + (
                ('scan',) if params.with_scan else ()):
            os.makedirs(os.path.join(output, sub, split), exist_ok=True)
    os.makedirs(os.path.join(output, 'annotations'), exist_ok=True)

    names = params.class_names
    categories = [{'id': i + 1, 'name': n, 'supercategory': 'person'} for i, n in enumerate(names)]
    coco = {s: {'info': {'description': f'AutoCobots synthetic pedestrians ({s})'},
                'images': [], 'annotations': [], 'categories': categories} for s in SPLITS}
    stats = {s: SplitStats() for s in SPLITS}
    groups_per_split: Dict[str, set] = {s: set() for s in SPLITS}
    split_uids: Dict[str, List[str]] = {s: [] for s in SPLITS}
    ann_id = 1
    metas: Dict[str, dict] = {}

    for image_id, f in enumerate(sorted(frames, key=lambda fr: fr.uid), start=1):
        if f.run_dir not in metas:
            metas[f.run_dir] = read_json(os.path.join(f.run_dir, 'meta.json'))
        cam = metas[f.run_dir]['camera']
        width, height = int(cam['width']), int(cam['height'])
        rec = f.record
        split = f.split
        shutil.copyfile(os.path.join(f.run_dir, rec['color']),
                        os.path.join(output, 'images', split, f.uid + '.png'))
        image = {'id': image_id, 'file_name': f'images/{split}/{f.uid}.png',
                 'width': width, 'height': height, 'scenario': f.scenario,
                 'run_id': f.run_id, 'group': f.group, 'stamp': rec.get('stamp'),
                 'camera': cam, 'camera_pose_world': rec.get('camera_pose_world'),
                 'robot_pose_world': rec.get('robot_pose_world')}
        if params.with_depth and rec.get('depth'):
            shutil.copyfile(os.path.join(f.run_dir, rec['depth']),
                            os.path.join(output, 'depth', split, f.uid + '.png'))
            image['depth_file'] = f'depth/{split}/{f.uid}.png'
        if params.with_scan and rec.get('scan'):
            shutil.copyfile(os.path.join(f.run_dir, rec['scan']),
                            os.path.join(output, 'scan', split, f.uid + '.json'))
            image['scan_file'] = f'scan/{split}/{f.uid}.json'
        coco[split]['images'].append(image)

        st = stats[split]
        st.frames += 1
        st.by_scenario[f.scenario] += 1
        groups_per_split[split].add(f.group)
        yolo = []
        for person in rec.get('persons', []):
            # persons with no visible pixel (e.g. fully behind a rack) are not annotated
            if person.get('role') not in ROLE_CLASSES or not person.get('bbox_visible'):
                continue
            keep = keep_person(person, params)
            coco[split]['annotations'].append(coco_annotation(ann_id, image_id, person, keep, params))
            ann_id += 1
            if keep:
                yolo.append(yolo_line(person, width, height, params))
                st.persons += 1
                st.by_role[person['role']] += 1
                st.by_distance[distance_bin(person.get('distance', math.inf))] += 1
                st.by_occlusion[OCCLUSION_NAMES.get(person.get('occlusion_level'), 'unknown')] += 1
                st.by_view[person.get('view', 'unknown')] += 1
            else:
                st.ignored += 1
        if not yolo:
            st.negatives += 1
        with open(os.path.join(output, 'labels', split, f.uid + '.txt'), 'w',
                  encoding='utf-8') as fh:
            fh.write('\n'.join(yolo) + ('\n' if yolo else ''))
        split_uids[split].append(f.uid)

    for s in SPLITS:
        stats[s].groups = len(groups_per_split[s])
        write_json(os.path.join(output, 'annotations', f'{s}.json'), coco[s])
    with open(os.path.join(output, 'data.yaml'), 'w', encoding='utf-8') as fh:
        fh.write(f'# YOLO dataset description (generated by build_person_dataset)\n'
                 f'path: {os.path.abspath(output)}\n'
                 f'train: images/train\nval: images/val\ntest: images/test\n'
                 f'names:\n' + ''.join(f'  {i}: {n}\n' for i, n in enumerate(names)))
    splits = {s: split_uids[s] for s in SPLITS}
    write_json(os.path.join(output, 'splits.json'), splits)
    if splits_file:
        os.makedirs(os.path.dirname(os.path.abspath(splits_file)), exist_ok=True)
        write_json(splits_file, splits)
    manifest = {
        'params': dict(asdict(params), class_names=list(names)),
        'sources': sources,
        'counts': {s: stats[s].as_dict() for s in SPLITS},
    }
    write_json(os.path.join(output, 'manifest.json'), manifest)
    with open(os.path.join(output, 'stats.md'), 'w', encoding='utf-8') as fh:
        fh.write(format_stats(stats, names))
    return manifest


def _parse_args(argv):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('inputs', nargs='+', help='capture run directories (searched recursively)')
    ap.add_argument('--output', required=True, help='output dataset directory')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--ratios', type=float, nargs=3, default=(0.7, 0.15, 0.15),
                    metavar=('TRAIN', 'VAL', 'TEST'))
    ap.add_argument('--test-scenarios', nargs='*', default=(),
                    help='scenarios held out entirely for the test split')
    ap.add_argument('--min-height-px', type=float, default=12.0)
    ap.add_argument('--min-visibility', type=float, default=0.1)
    ap.add_argument('--max-distance', type=float, default=10.0)
    ap.add_argument('--classes', choices=('roles', 'person'), default='roles')
    ap.add_argument('--no-depth', action='store_true')
    ap.add_argument('--no-scan', action='store_true')
    ap.add_argument('--splits-file', help='also write the split lists to this path')
    ap.add_argument('--overwrite', action='store_true')
    return ap.parse_args(argv)


def main(argv=None) -> int:
    args = _parse_args(argv)
    params = BuildParams(seed=args.seed, ratios=tuple(args.ratios),
                         test_scenarios=tuple(args.test_scenarios),
                         min_height_px=args.min_height_px, min_visibility=args.min_visibility,
                         max_distance=args.max_distance, classes=args.classes,
                         with_depth=not args.no_depth, with_scan=not args.no_scan)
    try:
        manifest = build(args.inputs, args.output, params, args.splits_file, args.overwrite)
    except (FileNotFoundError, FileExistsError, ValueError) as exc:
        print(f'[build_person_dataset] error: {exc}', file=sys.stderr)
        return 2
    counts = manifest['counts']
    print(f'[build_person_dataset] wrote {args.output}')
    for s in SPLITS:
        c = counts[s]
        print(f'  {s:5s}: {c["frames"]:5d} frames, {c["persons"]:5d} persons '
              f'{c["by_role"]}, {c["ignored"]} ignored')
    return 0


if __name__ == '__main__':
    sys.exit(main())
