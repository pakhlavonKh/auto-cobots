"""YAML configuration loading and package resource resolution."""

from __future__ import annotations

import os
from typing import Any, Iterable, Mapping, Optional

import yaml


class ConfigError(ValueError):
    """Raised for missing or malformed configuration."""


def load_yaml(path: str) -> Any:
    if not os.path.isfile(path):
        raise ConfigError(f'config file not found: {path}')
    with open(path, 'r', encoding='utf-8') as f:
        try:
            return yaml.safe_load(f)
        except yaml.YAMLError as exc:
            raise ConfigError(f'{path}: invalid YAML: {exc}') from exc


def require_keys(mapping: Mapping, keys: Iterable[str], context: str = 'config') -> None:
    if not isinstance(mapping, Mapping):
        raise ConfigError(f'{context}: expected a mapping, got {type(mapping).__name__}')
    missing = [k for k in keys if k not in mapping]
    if missing:
        raise ConfigError(f'{context}: missing required keys {missing}')


def package_share(package: str) -> Optional[str]:
    """Installed share directory of a ROS package, or None outside a ROS environment."""
    try:
        from ament_index_python.packages import (PackageNotFoundError,
                                                 get_package_share_directory)
    except ImportError:
        return None
    try:
        return get_package_share_directory(package)
    except (PackageNotFoundError, LookupError, ValueError):
        return None


def resolve_resource(name: str, package: str, subdir: str, source_dir: str,
                     extension: str = '') -> str:
    """Resolve a resource given as absolute path or bare name.

    Lookup order for bare names: <share of package>/<subdir>/, then the source tree
    directory ``source_dir`` (used by tests that run without a colcon build).
    """
    if os.path.isabs(name):
        if not os.path.isfile(name):
            raise ConfigError(f'file not found: {name}')
        return name
    filename = name if (not extension or name.endswith(extension)) else name + extension
    candidates = []
    share = package_share(package)
    if share:
        candidates.append(os.path.join(share, subdir, filename))
    candidates.append(os.path.join(source_dir, filename))
    for candidate in candidates:
        if os.path.isfile(candidate):
            return candidate
    raise ConfigError(f'{filename} not found in {candidates}')
