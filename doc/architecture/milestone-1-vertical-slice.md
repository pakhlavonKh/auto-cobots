# Milestone 1 — Vertical Slice Architecture (Simulation + LiDAR + Baseline SLAM)

This document describes the architecture, package mapping, ROS 2 interfaces, and coordinate frames for the Milestone 1 vertical slice of **AutoCobots**.

---

## 1. Package Mapping in the Repository

All ROS 2 packages reside directly within the existing repository directories without creating a parallel workspace:

| Repository Directory | ROS 2 Package | Build Type | Responsibility |
|---|---|---|---|
| `src/simulation/robot/` | `autocobots_description` | `ament_cmake` | Differential-drive AMR URDF/xacro, physical/sensor YAML parameters, `robot_state_publisher` launch |
| `src/simulation/worlds/` | `autocobots_gazebo` | `ament_cmake` | Static warehouse SDF world, simulation spawn config, `ros_gz_bridge` config, Gazebo launch |
| `src/slam/baseline/` | `autocobots_slam` | `ament_cmake` | SLAM Toolbox online async mapping config/launch, RViz2 profile, saved-map reproduction launch |
| `src/experiments/runner/` | `autocobots_runner` | `ament_python` | End-to-end demo launch, deterministic waypoint driver, interface/TF health checker, map statistics tool |

---

## 2. Data & Transform Flow

```mermaid
flowchart LR
    GZ["Gazebo Harmonic\n(warehouse.sdf + autocobot)"] -->|/clock, /scan, /odom,\n/tf, /joint_states,\n/ground_truth/odom| BR["ros_gz_bridge\n(parameter_bridge)"]
    BR -->|/cmd_vel| GZ
    BR -->|/joint_states| RSP["robot_state_publisher"]
    BR -->|/scan, /odom, /tf| SLAM["slam_toolbox\n(async_slam_toolbox_node)"]
    SLAM -->|/map & TF map->odom| RVIZ["RViz2\n(mapping.rviz)"]
    RSP -->|TF base_link->laser, wheels| RVIZ
    DRV["waypoint_drive /\nteleop_twist_keyboard"] -->|/cmd_vel| BR
    BR -->|/odom, /scan| DRV
    BR -.->|evaluation only\nnot bridged to /tf| GT["/ground_truth/odom"]
```

---

## 3. ROS 2 Topic Contract

All interfaces use standard ROS 2 message types configured in `src/simulation/worlds/config/bridge.yaml` and verified by `src/experiments/runner/config/slice_requirements.yaml`:

| Topic | Message Type | Producer | Consumers | Notes |
|---|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo (`ros_gz_bridge`) | All nodes (`use_sim_time:=true`) | Simulation clock |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `waypoint_drive` / teleop | Gazebo `DiffDrive` | Velocity command |
| `/odom` | `nav_msgs/msg/Odometry` | Gazebo `DiffDrive` | `waypoint_drive`, RViz2 | Wheel odometry in `odom` |
| `/scan` | `sensor_msgs/msg/LaserScan` | Gazebo `gpu_lidar` | `slam_toolbox`, `waypoint_drive`, RViz2 | 360 beams, 10 Hz, 0.12–12.0 m |
| `/tf` | `tf2_msgs/msg/TFMessage` | `DiffDrive`, `robot_state_publisher`, `slam_toolbox` | `slam_toolbox`, RViz2, `slice_check` | Transform tree |
| `/joint_states` | `sensor_msgs/msg/JointState` | Gazebo `JointStatePublisher` | `robot_state_publisher` | `left_wheel_joint`, `right_wheel_joint` |
| `/map` | `nav_msgs/msg/OccupancyGrid` | `slam_toolbox` | RViz2, `map_saver_cli` | 0.05 m/cell occupancy grid |
| `/robot_description` | `std_msgs/msg/String` | `robot_state_publisher` | `ros_gz_sim create`, RViz2 | Expanded URDF XML |
| `/ground_truth/odom` | `nav_msgs/msg/Odometry` | Gazebo `OdometryPublisher` | Offline evaluation (future) | Isolated (`world -> base_link_ground_truth`) |

---

## 4. Coordinate Frame Tree (REP-103 / REP-105)

```text
map                     (global SLAM frame, published by slam_toolbox)
 └── odom               (continuous odometry frame, map->odom published by slam_toolbox)
      └── base_link     (robot floor-projected axle center, odom->base_link from DiffDrive)
           ├── chassis
           ├── left_wheel / right_wheel
           ├── front_caster / rear_caster
           └── laser    (2D LiDAR optical center, fixed joint in URDF)
```

---

## 5. Robot & Environment Baseline

- **AMR (`autocobot.urdf.xacro` + `config/robot.yaml`)**:
  - Chassis: 0.50 m × 0.40 m × 0.15 m, 0.04 m ground clearance, 15.0 kg.
  - Drive wheels: radius 0.08 m, track separation 0.46 m, spherical collision geometry (`r = 0.08 m`) with cylindrical visuals to guarantee exact single-point floor contact at `y = ±separation/2`, max speed 1.0 m/s linear / 2.0 rad/s angular.
  - Casters: front and rear frictionless spheres (`mu1=0`, `mu2=0`, radius 0.04 m).
  - 2D LiDAR: mounted at `(0.15, 0.0, 0.215)` relative to `base_link`, 360 rays over `[-π, π - 2π/360]`, 10 Hz, Gaussian range noise σ = 0.01 m.
- **Warehouse (`warehouse.sdf`)**:
  - 16 m × 12 m interior (`x ∈ [-8, 8]`, `y ∈ [-6, 6]`), 3 parallel 8 m storage racks (`rack_a`, `rack_b`, `rack_c`), structural pillars, pallets, an office block, and wall-side boxes providing asymmetric geometric features for scan matching and loop closure.
