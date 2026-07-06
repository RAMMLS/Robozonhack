FROM ros:jazzy-ros-base-noble

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions \
    python3-pytest \
    python3-yaml \
    fluxbox \
    novnc \
    websockify \
    x11vnc \
    xterm \
    xvfb \
    ros-jazzy-ros-gz-sim \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-xacro \
    libgl1 \
    libglx-mesa0 \
    libxkbcommon-x11-0 \
    mesa-utils \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
