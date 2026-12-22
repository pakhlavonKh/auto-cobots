# AutoCobots Quickstart & Benchmark Reproduction Guide

## 1. Prerequisites
- Ubuntu 24.04 (native or WSL2 -- see wsl2-ubuntu24-setup.md)
- ROS 2 Jazzy & Gazebo Sim 8.15.0
- Python packages for RL benchmark: gymnasium, stable-baselines3

## 2. Build Workspace
    cd ~/auto-cobots
    bash scripts/build.sh
    source install/setup.bash

## 3. Reproduce Multi-Seed RL & Planner Benchmark (AC-58)
    source install/setup.bash
    for seed in 42 123 456; do
      python3 -m autocobots_rl_navigation.benchmark \
        --output-dir data/results/rl_benchmark/seed_${seed} \
        --seed ${seed} \
        --rl-timesteps 4096 \
        --episodes-per-layout 2
    done

Aggregated outputs are stored in data/results/rl_benchmark/multiseed_summary.{csv,json,md}.

## 4. Safety & Ethics Documentation (AC-59)
- ISO summaries: ref/standards/
- Privacy, bias & traceability matrix: doc/safety-and-ethics/
