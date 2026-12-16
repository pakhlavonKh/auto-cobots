"""Draw the labels of a capture run onto its images (visual label check).

  preview_person_dataset <run_dir> --out <dir> [--count 12] [--seed 0] [--frames 000010 ...]

Writes one annotated PNG per selected frame and ``contact_sheet.png`` (a grid of
thumbnails). Visible boxes are drawn in the role colour, amodal boxes in grey;
the caption is "<role> v=<visibility> d=<distance>".
"""

from __future__ import annotations

import argparse
import glob
import os
import random
import sys

from autocobots_dataset.storage import read_json

ROLE_BGR = {'worker': (0, 200, 255), 'visitor': (255, 120, 40), 'child': (60, 60, 255)}


def annotate(run_dir: str, record: dict):
    import cv2
    img = cv2.imread(os.path.join(run_dir, record['color']), cv2.IMREAD_COLOR)
    if img is None:
        raise FileNotFoundError(record['color'])
    for p in record.get('persons', []):
        color = ROLE_BGR.get(p.get('role'), (200, 200, 200))
        if p.get('bbox'):
            x0, y0, x1, y1 = (int(round(v)) for v in p['bbox'])
            cv2.rectangle(img, (x0, y0), (x1 - 1, y1 - 1), (150, 150, 150), 1)
        if p.get('bbox_visible'):
            x0, y0, x1, y1 = (int(round(v)) for v in p['bbox_visible'])
            cv2.rectangle(img, (x0, y0), (x1 - 1, y1 - 1), color, 2)
            text = f'{p.get("role")} v={p.get("visibility", 0):.2f} d={p.get("distance", 0):.1f}'
            cv2.putText(img, text, (x0, max(12, y0 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                        color, 1, cv2.LINE_AA)
    vp = record.get('viewpoint') or {}
    caption = f'{record.get("frame")} {vp.get("target", "")} t={record.get("stamp", 0):.1f}'
    cv2.putText(img, caption, (5, img.shape[0] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                (255, 255, 255), 1, cv2.LINE_AA)
    return img


def contact_sheet(images, columns: int = 4, thumb_width: int = 320):
    import cv2
    import numpy as np
    thumbs = []
    for img in images:
        h, w = img.shape[:2]
        thumbs.append(cv2.resize(img, (thumb_width, int(h * thumb_width / w))))
    th = max(t.shape[0] for t in thumbs)
    rows = (len(thumbs) + columns - 1) // columns
    sheet = np.zeros((rows * th, columns * thumb_width, 3), dtype=np.uint8)
    for i, t in enumerate(thumbs):
        r, c = divmod(i, columns)
        sheet[r * th:r * th + t.shape[0], c * thumb_width:(c + 1) * thumb_width] = t
    return sheet


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('run_dir')
    ap.add_argument('--out', required=True)
    ap.add_argument('--count', type=int, default=12)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--frames', nargs='*', default=None, help='frame names, e.g. 000010')
    ap.add_argument('--with-persons', action='store_true',
                    help='only sample frames that contain at least one visible person')
    args = ap.parse_args(argv)
    import cv2

    files = sorted(glob.glob(os.path.join(args.run_dir, 'labels', '*.json')))
    if not files:
        print(f'[preview] no labels in {args.run_dir}', file=sys.stderr)
        return 2
    if args.frames:
        wanted = set(args.frames)
        files = [f for f in files if os.path.splitext(os.path.basename(f))[0] in wanted]
    else:
        if args.with_persons:
            files = [f for f in files
                     if any(p.get('bbox_visible') for p in read_json(f).get('persons', []))]
        random.Random(args.seed).shuffle(files)
        files = sorted(files[:args.count])
    os.makedirs(args.out, exist_ok=True)
    images = []
    for path in files:
        rec = read_json(path)
        img = annotate(args.run_dir, rec)
        cv2.imwrite(os.path.join(args.out, rec['frame'] + '.png'), img)
        images.append(img)
    if images:
        cv2.imwrite(os.path.join(args.out, 'contact_sheet.png'), contact_sheet(images))
    print(f'[preview] wrote {len(images)} frame(s) to {args.out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
