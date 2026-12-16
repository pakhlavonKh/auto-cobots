"""Write a small processed dataset in the #29 format without Gazebo (for tests).

Depth images: static warehouse boxes and the floor are ray-cast per pixel; mannequins are
rendered with the dataset labeller's own model (autocobots_dataset.labels), which also
produces the labels (box3d_base, visibility, lidar_points, ...). Scans come from scan_sim.
Colour images are left blank: use evaluate_detections_3d --gt-boxes with this data.
"""

import json
import math
import os

import numpy as np

from scan_sim import HEIGHTS, Mannequin, simulate_scan, world_boxes

ROLE_IDS = {'worker': 1, 'visitor': 2, 'child': 3}
CAM_X, CAM_Z, LASER_X = 0.17, 0.60, 0.15


def _free(boxes, x, y, m):
    for b in boxes:
        c, s = math.cos(-b.yaw), math.sin(-b.yaw)
        lx, ly = c * (x - b.x) - s * (y - b.y), s * (x - b.x) + c * (y - b.y)
        if abs(lx) < b.size_x / 2 + m and abs(ly) < b.size_y / 2 + m:
            return False
    return abs(x) < 7.6 and abs(y) < 5.6


def _depth_background(boxes, t_world_cam, cam):
    """Per-pixel z-depth of the floor and the static boxes (vectorised slab test)."""
    u = np.arange(cam.width) + 0.5
    v = np.arange(cam.height) + 0.5
    uu, vv = np.meshgrid(u, v)
    rays = np.stack([(uu - cam.cx) / cam.fx, (vv - cam.cy) / cam.fy, np.ones_like(uu)], -1)
    R, o = t_world_cam[:3, :3], t_world_cam[:3, 3]
    d = rays @ R.T                                   # world direction per unit z-depth
    t = np.full(uu.shape, np.inf)
    with np.errstate(divide='ignore', invalid='ignore'):
        tf = -o[2] / d[..., 2]
    t = np.where((d[..., 2] < 0) & (tf > 0), tf, t)  # floor
    for b in boxes:
        c, s = math.cos(-b.yaw), math.sin(-b.yaw)
        ox, oy = c * (o[0] - b.x) - s * (o[1] - b.y), s * (o[0] - b.x) + c * (o[1] - b.y)
        dx, dy = c * d[..., 0] - s * d[..., 1], s * d[..., 0] + c * d[..., 1]
        z0, z1 = b.z - b.size_z / 2, b.z + b.size_z / 2
        tmin = np.full(uu.shape, -np.inf)
        tmax = np.full(uu.shape, np.inf)
        for oc, dc, lo, hi in ((ox, dx, -b.size_x / 2, b.size_x / 2),
                               (oy, dy, -b.size_y / 2, b.size_y / 2),
                               (o[2], d[..., 2], z0, z1)):
            with np.errstate(divide='ignore', invalid='ignore'):
                t1, t2 = (lo - oc) / dc, (hi - oc) / dc
            par = np.abs(dc) < 1e-12
            inside = (oc >= lo) & (oc <= hi)
            t1 = np.where(par, np.where(inside, -np.inf, np.inf), t1)
            t2 = np.where(par, np.where(inside, np.inf, -np.inf), t2)
            tmin = np.maximum(tmin, np.minimum(t1, t2))
            tmax = np.minimum(tmax, np.maximum(t1, t2))
        hit = (tmax >= tmin) & (tmin > 0)
        t = np.where(hit & (tmin < t), tmin, t)
    return t.astype(np.float32)                       # t is z-depth (rays have z = 1)


def make_dataset(out_dir, repo_root, n_frames=20, seed=0, split='test'):
    import cv2
    from autocobots_dataset import geometry3d as g3
    from autocobots_dataset.build import BuildParams, coco_annotation, keep_person
    from autocobots_dataset.labels import (LabelParams, ModelCache, PersonState,
                                           _label_person, label_frame)

    rng = np.random.default_rng(seed)
    boxes = world_boxes(repo_root)
    cam = g3.PinholeCamera.from_fov(640, 360, 1.2)
    models, lp, bp = ModelCache(), LabelParams(), BuildParams()
    R_base_opt = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)
    T_base_cam = g3.make_transform(R_base_opt, [CAM_X, 0.0, CAM_Z])
    for sub in ('images', 'depth', 'scan', 'annotations'):
        os.makedirs(os.path.join(out_dir, sub, split) if sub != 'annotations'
                    else os.path.join(out_dir, sub), exist_ok=True)
    coco = {'images': [], 'annotations': [], 'categories': [{'id': 1, 'name': 'person'}]}
    ann_id = 1
    for k in range(n_frames):
        while True:
            rx, ry = rng.uniform(-7.4, 7.4), rng.uniform(-5.4, 5.4)
            if _free(boxes, rx, ry, 0.5):
                break
        ryaw = rng.uniform(-math.pi, math.pi)
        people = []
        for j in range(int(rng.integers(1, 4))):
            for _ in range(200):
                dist, bearing = rng.uniform(1.0, 8.5), rng.uniform(-0.55, 0.55)
                x = rx + dist * math.cos(ryaw + bearing)
                y = ry + dist * math.sin(ryaw + bearing)
                if _free(boxes, x, y, 0.3) and all(math.hypot(x - p.x, y - p.y) > 0.8 for p in people):
                    people.append(Mannequin(x, y, rng.uniform(-math.pi, math.pi),
                                            ('worker', 'visitor', 'child')[j % 3]))
                    break
        T_world_base = g3.planar_transform(rx, ry, ryaw)
        T_world_cam = T_world_base @ T_base_cam
        states = [PersonState(i + 1, f'p{i}', ROLE_IDS[p.role], p.x, p.y, p.yaw,
                              HEIGHTS[p.role], p.role == 'worker', 0.2) for i, p in enumerate(people)]
        depth = _depth_background(boxes, T_world_cam, cam)
        for s in states:
            out = _label_person(s, T_world_cam, cam, None, models, lp, None, None)
            if out is not None:
                depth = np.minimum(depth, out[1])
        depth = depth + rng.normal(0, 0.005, depth.shape).astype(np.float32)
        lx, ly = rx + LASER_X * math.cos(ryaw), ry + LASER_X * math.sin(ryaw)
        ranges, amin, inc = simulate_scan((lx, ly, ryaw), boxes, people, seed=seed * 1000 + k)
        T_world_laser = g3.planar_transform(lx, ly, ryaw, 0.215)
        pts = [(lx + r * math.cos(ryaw + amin + i * inc), ly + r * math.sin(ryaw + amin + i * inc))
               for i, r in enumerate(ranges) if math.isfinite(r)]
        labels, _ = label_frame(states, T_world_cam, cam, depth, models, lp,
                                np.array(pts), T_world_base)
        uid = f'synth_{k:04d}'
        cv2.imwrite(os.path.join(out_dir, 'images', split, uid + '.png'),
                    np.zeros((cam.height, cam.width, 3), np.uint8))
        mm = np.where(np.isfinite(depth) & (depth >= lp.depth_near) & (depth <= lp.depth_far),
                      np.round(depth * 1000), 0).astype(np.uint16)
        cv2.imwrite(os.path.join(out_dir, 'depth', split, uid + '.png'), mm)
        with open(os.path.join(out_dir, 'scan', split, uid + '.json'), 'w') as fh:
            json.dump({'angle_min': amin, 'angle_increment': inc, 'range_min': 0.12,
                       'range_max': 12.0,
                       'ranges': [r if math.isfinite(r) else None for r in ranges],
                       'T_world_laser': T_world_laser.tolist()}, fh)
        coco['images'].append({'id': k + 1, 'file_name': f'images/{split}/{uid}.png',
                               'width': cam.width, 'height': cam.height,
                               'camera': cam.as_dict(),
                               'camera_pose_world': T_world_cam.tolist(),
                               'robot_pose_world': [rx, ry, ryaw],
                               'depth_file': f'depth/{split}/{uid}.png',
                               'scan_file': f'scan/{split}/{uid}.json'})
        for lab in labels:
            coco['annotations'].append(coco_annotation(ann_id, k + 1, lab, keep_person(lab, bp), bp))
            ann_id += 1
    with open(os.path.join(out_dir, 'annotations', f'{split}.json'), 'w') as fh:
        json.dump(coco, fh)
    return out_dir
