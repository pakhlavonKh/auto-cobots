# AutoCobots development image: Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic.
#   Build:  docker compose -f docker/docker-compose.yml build
# The repository is bind-mounted at /autocobots; colcon build/install/log go to
# the named volume /colcon so build artefacts never land in the source tree.
FROM osrf/ros:jazzy-desktop-full

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-ros-gz \
        ros-jazzy-slam-toolbox \
        ros-jazzy-navigation2 \
        ros-jazzy-nav2-bringup \
        ros-jazzy-teleop-twist-keyboard \
        ros-jazzy-xacro \
        ros-jazzy-robot-state-publisher \
        ros-jazzy-tf2-tools \
        ros-jazzy-rosbridge-suite \
        python3-pytest \
        python3-yaml \
        python3-pip \
        python3-opencv \
        python3-fastapi \
        python3-uvicorn \
        python3-httpx \
        nodejs \
        npm \
        mesa-utils \
        git \
    && rm -rf /var/lib/apt/lists/*

# Person detector runtime (issue #30); no apt package on Ubuntu 24.04.
RUN pip3 install --no-cache-dir --break-system-packages "onnxruntime>=1.18,<2"

ENV ROS_DISTRO=jazzy \
    COLCON_BUILD_BASE=/colcon/build \
    COLCON_INSTALL_BASE=/colcon/install \
    COLCON_LOG_PATH=/colcon/log \
    QT_QPA_PLATFORM=xcb \
    RCUTILS_COLORIZED_OUTPUT=1

COPY docker/entrypoint.sh /entrypoint.sh
RUN sed -i 's/\r$//' /entrypoint.sh && chmod +x /entrypoint.sh \
    && echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc \
    && echo '[ -f /colcon/install/setup.bash ] && source /colcon/install/setup.bash' >> /root/.bashrc \
    && git config --system --add safe.directory '*'

WORKDIR /autocobots
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
