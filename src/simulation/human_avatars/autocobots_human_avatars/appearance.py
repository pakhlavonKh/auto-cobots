"""Kinematic mannequin SDF models for simulated people.

A mannequin is a static, visual-only Gazebo model built from primitives (two legs,
torso, two arms, head, optional hard hat). It is moved every simulation tick by the
avatar driver (set_pose_vector). Rendering sensors (gpu_lidar, rgbd_camera) see it;
physics does not (no collision), so contacts are measured by the clearance metrics
instead of being resolved by the physics engine. See ADR-005.

Body proportions are fractions of the total height H; the model frame is on the
floor between the feet, x forward (walking direction), z up.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Tuple
from xml.sax.saxutils import escape

from autocobots_human_avatars.profiles import RGBA, RoleProfile

# Fractions of height
LEG_LENGTH = 0.50
LEG_RADIUS = 0.036
LEG_OFFSET_Y = 0.055
TORSO_HEIGHT = 0.31
TORSO_WIDTH = 0.235
TORSO_DEPTH = 0.13
ARM_LENGTH = 0.33
ARM_RADIUS = 0.022
NECK = 0.03
HEAD_RADIUS = 0.075
HAT_HEIGHT = 0.035


@dataclass(frozen=True)
class Part:
    name: str
    shape: str                       # 'box' | 'cylinder' | 'sphere'
    xyz: Tuple[float, float, float]
    dims: Tuple[float, ...]          # box (sx, sy, sz) | cylinder (r, length) | sphere (r,)
    color: RGBA


def body_parts(height: float, colors) -> List[Part]:
    h = height
    leg_len = LEG_LENGTH * h
    torso_h = TORSO_HEIGHT * h
    torso_w = TORSO_WIDTH * h
    torso_bottom = leg_len
    torso_top = leg_len + torso_h
    arm_r = ARM_RADIUS * h
    arm_len = ARM_LENGTH * h
    arm_y = torso_w / 2.0 + arm_r + 0.005
    head_r = HEAD_RADIUS * h
    head_z = torso_top + NECK * h + head_r

    parts = [
        Part('leg_left', 'cylinder', (0.0, LEG_OFFSET_Y * h, leg_len / 2.0),
             (LEG_RADIUS * h, leg_len), colors['bottom']),
        Part('leg_right', 'cylinder', (0.0, -LEG_OFFSET_Y * h, leg_len / 2.0),
             (LEG_RADIUS * h, leg_len), colors['bottom']),
        Part('torso', 'box', (0.0, 0.0, torso_bottom + torso_h / 2.0),
             (TORSO_DEPTH * h, torso_w, torso_h), colors['top']),
        Part('arm_left', 'cylinder', (0.0, arm_y, torso_top - arm_len / 2.0),
             (arm_r, arm_len), colors['arms']),
        Part('arm_right', 'cylinder', (0.0, -arm_y, torso_top - arm_len / 2.0),
             (arm_r, arm_len), colors['arms']),
        Part('neck', 'cylinder', (0.0, 0.0, torso_top + NECK * h / 2.0),
             (0.35 * head_r, NECK * h + 0.01), colors['skin']),
        Part('head', 'sphere', (0.0, 0.0, head_z), (head_r,), colors['skin']),
    ]
    if colors.get('hat') is not None:
        parts.append(Part('hat', 'cylinder', (0.0, 0.0, head_z + 0.55 * head_r),
                          (1.08 * head_r, HAT_HEIGHT * h), colors['hat']))
    return parts


def total_height(height: float, with_hat: bool) -> float:
    """Height of the highest point of the mannequin above the floor."""
    head_z = (LEG_LENGTH + TORSO_HEIGHT + NECK + HEAD_RADIUS) * height
    top = head_z + HEAD_RADIUS * height
    if with_hat:
        top = max(top, head_z + 0.55 * HEAD_RADIUS * height + HAT_HEIGHT * height / 2.0)
    return top


def _geometry(part: Part) -> str:
    if part.shape == 'box':
        return f'<box><size>{part.dims[0]:.4f} {part.dims[1]:.4f} {part.dims[2]:.4f}</size></box>'
    if part.shape == 'cylinder':
        return (f'<cylinder><radius>{part.dims[0]:.4f}</radius>'
                f'<length>{part.dims[1]:.4f}</length></cylinder>')
    if part.shape == 'sphere':
        return f'<sphere><radius>{part.dims[0]:.4f}</radius></sphere>'
    raise ValueError(f'unknown shape {part.shape}')


def _material(color: RGBA) -> str:
    rgba = ' '.join(f'{c:.3f}' for c in color)
    return f'<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>'


def mannequin_sdf(name: str, profile: RoleProfile, x: float = 0.0, y: float = 0.0,
                  yaw: float = 0.0, height: Optional[float] = None) -> str:
    """SDF <model> snippet for a mannequin of the given role profile."""
    h = profile.height if height is None else float(height)
    visuals = []
    for part in body_parts(h, profile.colors):
        px, py, pz = part.xyz
        visuals.append(
            f'<visual name="{part.name}"><pose>{px:.4f} {py:.4f} {pz:.4f} 0 0 0</pose>'
            f'<geometry>{_geometry(part)}</geometry>{_material(part.color)}</visual>')
    return (
        f'<model name="{escape(name)}">'
        f'<static>true</static>'
        f'<pose>{x:.4f} {y:.4f} 0 0 0 {yaw:.4f}</pose>'
        f'<link name="body">{"".join(visuals)}</link>'
        f'</model>')
