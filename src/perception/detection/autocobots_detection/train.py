"""Fine-tune a YOLO person detector on the synthetic dataset and export it to ONNX (issue #30).

Runs offline on a machine with PyTorch + Ultralytics (a GPU, or Colab); the ROS node only needs
onnxruntime. Not part of the runtime package dependencies.

    pip install ultralytics            # brings PyTorch
    train_person_detector --data data/processed/person_dataset/<name>_person/data.yaml \
        --base yolo11n.pt --epochs 100 --device 0 --name v1

Outputs:
    models/checkpoints/detector/<name>/        Ultralytics run (weights, curves, args.yaml)
    models/exported/person_detector.onnx       fixed-size ONNX (default 384 x 640, fits 640 x 360)
    models/metadata/person_detector_<name>.yaml   training config + dataset manifest + val metrics
Weights are git-ignored; share the .onnx through the team drive or a GitHub release.
"""

from __future__ import annotations

import argparse
import datetime
import hashlib
import json
import os
import shutil
import sys

import yaml


def _sha256(path: str) -> str:
    h = hashlib.sha256()
    with open(path, 'rb') as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def _parse(argv):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--data', required=True, help='data.yaml written by build_person_dataset')
    ap.add_argument('--base', default='yolo11n.pt', help='pretrained weights (COCO) to start from')
    ap.add_argument('--epochs', type=int, default=100)
    ap.add_argument('--imgsz', type=int, default=640, help='training size (long side)')
    ap.add_argument('--export-hw', type=int, nargs=2, default=(384, 640), metavar=('H', 'W'),
                    help='ONNX input size; 384x640 holds the 640x360 camera with little padding')
    ap.add_argument('--batch', type=int, default=16)
    ap.add_argument('--device', default='', help="'0' for the first GPU, 'cpu', '' = auto")
    ap.add_argument('--seed', type=int, default=30)
    ap.add_argument('--name', default=datetime.date.today().strftime('%Y%m%d'))
    ap.add_argument('--repo-root', default=os.environ.get('AUTOCOBOTS_REPO_ROOT', os.getcwd()))
    ap.add_argument('--patience', type=int, default=30)
    return ap.parse_args(argv)


def main(argv=None) -> int:
    args = _parse(argv)
    try:
        from ultralytics import YOLO
    except ImportError:
        print('ultralytics is not installed: pip install ultralytics', file=sys.stderr)
        return 2

    root = os.path.abspath(args.repo_root)
    with open(args.data, encoding='utf-8') as fh:
        data_cfg = yaml.safe_load(fh)
    manifest_path = os.path.join(os.path.dirname(os.path.abspath(args.data)), 'manifest.json')
    manifest = json.load(open(manifest_path, encoding='utf-8')) if os.path.isfile(manifest_path) else {}

    project = os.path.join(root, 'models', 'checkpoints', 'detector')
    model = YOLO(args.base)
    # Synthetic images have no motion blur and one lighting setup: keep colour/geometry
    # augmentation on, but no left-right flip changes nothing semantically, so keep the default.
    model.train(data=os.path.abspath(args.data), epochs=args.epochs, imgsz=args.imgsz,
                batch=args.batch, device=args.device or None, seed=args.seed, deterministic=True,
                project=project, name=args.name, exist_ok=True, patience=args.patience)
    run_dir = os.path.join(project, args.name)
    best = os.path.join(run_dir, 'weights', 'best.pt')
    trained = YOLO(best)
    val = trained.val(data=os.path.abspath(args.data), split='val', imgsz=args.imgsz,
                      device=args.device or None, project=project, name=args.name + '_val',
                      exist_ok=True)

    onnx_path = trained.export(format='onnx', imgsz=list(args.export_hw), opset=17,
                               simplify=True, dynamic=False)
    out_dir = os.path.join(root, 'models', 'exported')
    os.makedirs(out_dir, exist_ok=True)
    target = os.path.join(out_dir, 'person_detector.onnx')
    shutil.copyfile(onnx_path, target)
    shutil.copyfile(onnx_path, os.path.join(out_dir, f'person_detector_{args.name}.onnx'))

    meta = {
        'model': 'person_detector', 'version': args.name,
        'created': datetime.datetime.now().isoformat(timespec='seconds'),
        'issue': 30,
        'base_weights': args.base, 'framework': 'ultralytics',
        'classes': [str(v) for _, v in sorted(dict(enumerate(data_cfg['names'])).items())]
        if isinstance(data_cfg.get('names'), list) else
        [str(data_cfg['names'][k]) for k in sorted(data_cfg['names'])],
        'train': {'epochs': args.epochs, 'imgsz': args.imgsz, 'batch': args.batch,
                  'seed': args.seed, 'patience': args.patience},
        'export': {'format': 'onnx', 'input_hw': list(args.export_hw), 'opset': 17,
                   'file': 'models/exported/person_detector.onnx', 'sha256': _sha256(target)},
        'dataset': {'data_yaml': os.path.relpath(os.path.abspath(args.data), root),
                    'manifest': manifest.get('counts', manifest)},
        'val_metrics_ultralytics': {k: float(v) for k, v in val.results_dict.items()},
    }
    meta_dir = os.path.join(root, 'models', 'metadata')
    os.makedirs(meta_dir, exist_ok=True)
    meta_path = os.path.join(meta_dir, f'person_detector_{args.name}.yaml')
    with open(meta_path, 'w', encoding='utf-8') as fh:
        yaml.safe_dump(meta, fh, sort_keys=False, allow_unicode=True)
    print(f'exported {target}\nmetadata {meta_path}\n'
          f'next: ros2 run autocobots_detection evaluate_person_detector --model {target} --dataset '
          f'{os.path.dirname(os.path.abspath(args.data))} --split test')
    return 0


if __name__ == '__main__':
    sys.exit(main())
