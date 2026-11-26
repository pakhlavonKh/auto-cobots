# ADR-001: Containerized Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic Environment

- **Date:** 2026-11-17
- **Status:** Accepted

## Context

The development host runs Windows 11 without native ROS 2 Jazzy or Gazebo Harmonic packages installed. ROS 2 Jazzy targets Ubuntu 24.04 (Noble), and Gazebo Harmonic is the officially paired simulator via `ros_gz` (`ros-jazzy-ros-gz`).

## Decision

Provide a reproducible Docker development environment under `docker/` based on `osrf/ros:jazzy-desktop-full` (Ubuntu 24.04 + ROS 2 Jazzy):

- `docker/Dockerfile` installs `ros-jazzy-ros-gz`, `ros-jazzy-slam-toolbox`, `ros-jazzy-navigation2`, `ros-jazzy-nav2-bringup`, `ros-jazzy-teleop-twist-keyboard`, `ros-jazzy-xacro`, `ros-jazzy-robot-state-publisher`, `ros-jazzy-tf2-tools`, `python3-pytest`, `python3-yaml`, and `mesa-utils`.
- `docker/docker-compose.yml` bind-mounts the repository root to `/autocobots` and uses a named Docker volume (`colcon:/colcon`) for `COLCON_BUILD_BASE`, `COLCON_INSTALL_BASE`, and `COLCON_LOG_PATH` so build artifacts do not pollute the repository tree or conflict with host OS files.
- GUI applications (`gz sim`, `rviz2`) support WSLg forwarding on Windows 11 Docker Desktop as well as `.env` overrides for native Linux X11 hosts, and headless CI/smoke verification uses `-s --headless-rendering`.

## Consequences

- Every team member runs the exact same ROS 2 Jazzy + Gazebo Harmonic toolchain regardless of host OS.
- Native Ubuntu 24.04 setups remain supported by running `scripts/build.sh` and `scripts/test.sh` directly without Docker.
- Shell scripts and ROS text assets must preserve LF line endings (enforced via `.gitattributes`).
