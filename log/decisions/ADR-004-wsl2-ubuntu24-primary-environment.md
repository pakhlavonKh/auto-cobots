# ADR-004: Native WSL2 Ubuntu 24.04 Execution & Linux-Cache Colcon Artifacts

- **Date:** 2026-11-17
- **Status:** Accepted

## Context

When running natively inside `Ubuntu-24.04` WSL2 against the repository mounted on Windows (`/mnt/d/Uni/Graduation Project/AutoCobots`), two filesystem constraints apply:

1. Windows DrvFs (`/mnt/d` 9p mount without metadata) rejects CMake `configure_file` permission updates (`Operation not permitted`) and `--symlink-install` symlinks inside `build/` and `install/`.
2. The parent folder `Graduation Project` contains a space, which breaks ROS 2 `ament` shebangs and unquoted `xacro` command substitutions if `install/` lives under that path.

## Decision

1. Use the `Ubuntu-24.04` WSL2 distribution directly with native ROS 2 Jazzy, Gazebo Harmonic (`8.15.0`), SLAM Toolbox, and Nav2 packages as the primary development environment (keeping `docker/` as an optional containerized fallback).
2. In `scripts/build.sh`, `scripts/save_map.sh`, and `scripts/smoke_test.sh`, automatically default `COLCON_BUILD_BASE`, `COLCON_INSTALL_BASE`, and `COLCON_LOG_PATH` to `$HOME/.cache/autocobots/{build,install,log}` whenever `REPO_ROOT` is on a WSL Windows mount (`/mnt/*`), unless explicitly overridden by environment variables.

## Consequences

- `colcon build --base-paths src --symlink-install` succeeds natively in WSL2 without creating a second workspace or copying source files out of `D:\Uni\Graduation Project\AutoCobots`.
- `install/` lives on fast Linux ext4 without spaces in paths, while source code and `data/results/` stay directly on the repository checkout.
- Native Ubuntu installations (not under `/mnt/*`) and Docker (`/colcon`) retain their existing defaults.
