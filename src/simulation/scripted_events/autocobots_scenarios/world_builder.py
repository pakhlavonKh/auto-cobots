"""Generate a scenario world: base world + avatar mannequins + parked props.

  ros2 run autocobots_scenarios build_world <scenario> <out.sdf> [--base-world path]

The base world stays the single source of truth for the static layout; scenario
worlds are generated at launch time (never committed).
"""

from __future__ import annotations

import argparse
import os
import sys
import xml.etree.ElementTree as ET
from typing import Optional

from autocobots_common.config import ConfigError, resolve_resource
from autocobots_human_avatars.appearance import mannequin_sdf
from autocobots_human_avatars.profiles import load_profiles

from autocobots_scenarios.scenario import PropSpec, Scenario, load_scenario

_SOURCE_WORLDS_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
    'worlds', 'worlds')


def resolve_base_world(world: str) -> str:
    return resolve_resource(world, 'autocobots_gazebo', 'worlds', _SOURCE_WORLDS_DIR)


def prop_sdf(prop: PropSpec, x: float, y: float, z: float, yaw: float) -> str:
    sx, sy, sz = prop.size
    rgba = ' '.join(f'{c:.3f}' for c in prop.color)
    geom = f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>'
    return (
        f'<model name="{prop.name}"><static>true</static>'
        f'<pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.4f}</pose>'
        f'<link name="link">'
        f'<collision name="collision">{geom}</collision>'
        f'<visual name="visual">{geom}'
        f'<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual>'
        f'</link></model>')


def build_world(scenario: Scenario, base_world_path: str,
                avatars_config: Optional[str] = None) -> ET.ElementTree:
    tree = ET.parse(base_world_path)
    world = tree.getroot().find('world')
    existing = {m.get('name') for m in world.findall('model')}
    profiles = load_profiles(avatars_config)

    world.append(ET.Comment(f' ===== scenario: {scenario.name} (generated) ===== '))
    for avatar in scenario.avatars:
        if avatar.name in existing:
            raise ConfigError(f'avatar {avatar.name} clashes with a world model')
        state = avatar.trajectory.sample(0.0)
        world.append(ET.fromstring(mannequin_sdf(
            avatar.name, profiles[avatar.role], state.x, state.y, state.yaw, avatar.height)))
    for prop in scenario.props:
        if prop.name in existing:
            raise ConfigError(f'prop {prop.name} clashes with a world model')
        world.append(ET.fromstring(prop_sdf(prop, *scenario.parked_pose(prop.name))))
    for event in scenario.events:
        if event.action == 'move_model' and event.entity not in existing:
            raise ConfigError(f'event {event.id}: model {event.entity!r} not in base world')
    return tree


def write_world(scenario: Scenario, base_world_path: str, out_path: str,
                avatars_config: Optional[str] = None) -> str:
    tree = build_world(scenario, base_world_path, avatars_config)
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    tmp = out_path + '.tmp'
    tree.write(tmp, encoding='unicode', xml_declaration=True)
    os.replace(tmp, out_path)
    return out_path


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('scenario', help='scenario name or YAML path')
    parser.add_argument('output', help='generated world SDF path')
    parser.add_argument('--base-world', default=None,
                        help='base world (default: the scenario world entry)')
    args = parser.parse_args(argv)
    try:
        scenario = load_scenario(args.scenario)
        base = resolve_base_world(args.base_world or scenario.world)
        write_world(scenario, base, args.output)
    except (ConfigError, OSError, ET.ParseError) as exc:
        print(f'[build_world] error: {exc}', file=sys.stderr)
        return 2
    print(f'[build_world] {scenario.name}: {args.output}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
