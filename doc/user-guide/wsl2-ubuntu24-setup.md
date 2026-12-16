# WSL2 (Ubuntu 24.04) Environment & Dependency Record

This guide records the verified Windows 11 + WSL2 (`Ubuntu-24.04`) development environment, installed ROS 2 Jazzy + Gazebo Harmonic dependencies, and exact build/run commands for **AutoCobots**.

---

## 1. Verified Environment & Installed Versions

Verified inside `wsl -d Ubuntu-24.04`:

| Component | Package / Source | Verified Version |
|---|---|---|
| **WSL2 & WSLg** | Windows Subsystem for Linux | WSL `2.7.12.0`, Kernel `6.18.33.2-microsoft-standard-WSL2`, WSLg `1.0.73.2` |
| **OS** | `Ubuntu-24.04` WSL2 distro | `Ubuntu 24.04.5 LTS (Noble Numbat)` (`LANG=C.UTF-8`) |
| **ROS 2 Jazzy Desktop** | `ros-jazzy-desktop` | `0.11.0-1noble.20261105.164848` |
| **Gazebo Harmonic + `ros_gz`** | `ros-jazzy-ros-gz` | `1.0.25-1noble.20261105.155008` (`Gazebo Sim 8.15.0`) |
| **SLAM Toolbox** | `ros-jazzy-slam-toolbox` | `2.8.5-1noble.20261105.115130` |
| **Navigation2 (Nav2)** | `ros-jazzy-navigation2`, `ros-jazzy-nav2-bringup` | `1.3.14-1noble.20261109.092756` / `1.3.14-1noble.20261109.092855` |
| **ROS Tools & Modeling** | `ros-jazzy-xacro`, `ros-jazzy-teleop-twist-keyboard`, `ros-jazzy-tf2-tools`, `ros-dev-tools` | Installed from `ros2-apt-source` (`noble`) |
| **Build & Dependency Tools** | `python3-colcon-common-extensions`, `python3-rosdep` | `colcon-core 0.21.3`, `rosdep 0.27.0` |
| **Python 3 & Test Tools** | `python3`, `python3-pip`, `python3-pytest`, `python3-yaml`, `python3-venv` | `Python 3.12.3`, `pip 24.0`, `pytest 7.4.4`, `PyYAML 6.0.1` |
| **Git** | `git` | `2.43.0` |
| **OpenGL / WSLg Diagnostics** | `mesa-utils` | Mesa `25.2.8` (OpenGL `4.5` via `llvmpipe` default; `4.6` accelerated via `GALLIUM_DRIVER=d3d12`) |

---

## 2. Official Installation Commands (Ubuntu 24.04 Noble)

Used to provision the `Ubuntu-24.04` WSL2 instance:

```bash
# 1. Configure official ROS 2 Jazzy apt repository (ros2-apt-source)
sudo apt-get update && sudo apt-get install -y --no-install-recommends curl ca-certificates gnupg
DEB_URL=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | python3 -c '
import json, sys
for a in json.load(sys.stdin).get("assets", []):
    if a.get("name", "").startswith("ros2-apt-source_") and "noble" in a.get("name", "") and a.get("name", "").endswith(".deb"):
        print(a["browser_download_url"]); break
')
curl -fsSL -o /tmp/ros2-apt-source.deb "$DEB_URL"
sudo dpkg -i /tmp/ros2-apt-source.deb
rm -f /tmp/ros2-apt-source.deb

# 2. Install ROS 2 Jazzy + Gazebo Harmonic + SLAM Toolbox + Nav2 + Dev Tools
sudo apt-get update
sudo apt-get install -y --no-install-recommends \
    ros-jazzy-desktop \
    ros-jazzy-ros-gz \
    ros-jazzy-slam-toolbox \
    ros-jazzy-navigation2 \
    ros-jazzy-nav2-bringup \
    ros-jazzy-xacro \
    ros-jazzy-teleop-twist-keyboard \
    ros-jazzy-tf2-tools \
    ros-dev-tools \
    python3-pip \
    python3-pytest \
    python3-opencv \
    mesa-utils

# Person detector runtime (issue #30)
pip3 install --user --break-system-packages "onnxruntime>=1.18,<2"

# 3. Initialize rosdep & shell environment
sudo rosdep init
rosdep update
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
echo "[ -f ~/.cache/autocobots/install/setup.bash ] && source ~/.cache/autocobots/install/setup.bash" >> ~/.bashrc
```

---

## 3. Build, Test, and Run inside WSL2

From an `Ubuntu-24.04` WSL2 shell:

```bash
cd "/mnt/d/Uni/Graduation Project/AutoCobots"

# Verify system dependencies
rosdep check --from-paths src --ignore-src

# Build all packages under src/
# (On /mnt/* WSL mounts, colcon artifacts automatically go to ~/.cache/autocobots/
#  to avoid Windows DrvFs chmod/symlink errors and spaces in repository paths.)
bash scripts/build.sh
source ~/.cache/autocobots/install/setup.bash

# Run automated unit & configuration tests
bash scripts/test.sh -v

# Launch Gazebo warehouse + AMR + SLAM Toolbox + RViz2 (manual teleop)
ros2 launch autocobots_runner mapping_demo.launch.py
# In a second WSL2 terminal:
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# Or launch with scripted autonomous 9-waypoint mapping loop
ros2 launch autocobots_runner mapping_demo.launch.py drive:=true

# Save current SLAM map + pose graph
bash scripts/save_map.sh warehouse

# Reproduce a saved map in RViz2
ros2 launch autocobots_slam view_map.launch.py map:="/mnt/d/Uni/Graduation Project/AutoCobots/data/results/maps/<run_dir>/map.yaml"

# Run full automated headless smoke test
bash scripts/smoke_test.sh
```

---

## 4. WSLg & Graphics Notes

- WSLg sets `DISPLAY=:0`, `WAYLAND_DISPLAY=wayland-0`, and `XDG_RUNTIME_DIR=/run/user/1000` automatically.
- By default, Mesa uses software `llvmpipe` (OpenGL 4.5). To use Direct3D 12 GPU acceleration via WSL2 `/dev/dxg`, export `GALLIUM_DRIVER=d3d12` before launching `gz sim` or `rviz2` (verified OpenGL `4.6` accelerated).
- When displaying an `OccupancyGrid` in RViz2 on ROS 2 Jazzy (`rviz_rendering` GLSL 1.20), Ogre logs a known upstream link message (`indexed_8bit_image.frag: active samplers with a different type refer to the same texture image unit`) during initial swatch shader compilation; both `mapping_demo.launch.py` and `view_map.launch.py` continue running cleanly.

### Optional Windows X Server (`VcXsrv`) Bypass for WSLg `[WARN:COPY MODE]`

If WSLg fails to allocate `/mnt/shared_memory` (`rdp_allocate_shared_memory: Input/output error`) and shows blank `[WARN:COPY MODE]` taskbar previews on Windows 11:

1. **Install and start VcXsrv on Windows**:
   ```powershell
   winget install -e --id marha.VcXsrv
   & "C:\Program Files\VcXsrv\vcxsrv.exe" :0 -multiwindow -clipboard -wgl -ac
   ```
2. **Route WSL2 GUI apps to VcXsrv from `Ubuntu-24.04`**:
   ```bash
   unset WAYLAND_DISPLAY
   export DISPLAY="$(ip route show default | awk '{print $3}'):0"
   export QT_QPA_PLATFORM=xcb
   export GALLIUM_DRIVER=d3d12
   ros2 launch autocobots_runner mapping_demo.launch.py drive:=true
   ```
