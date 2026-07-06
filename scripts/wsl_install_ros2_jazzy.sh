#!/usr/bin/env bash
set -euo pipefail

if [[ "$(lsb_release -sc)" != "noble" ]]; then
  echo "Expected Ubuntu 24.04 noble for ROS 2 Jazzy, got $(lsb_release -sc)." >&2
  exit 1
fi

sudo apt-get update
sudo apt-get install -y software-properties-common curl gnupg lsb-release
sudo add-apt-repository universe -y
sudo apt-get update

ROS_APT_SOURCE_VERSION="$(
  curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest |
    grep -F '"tag_name"' |
    awk -F\" '{print $4}'
)"

if [[ -z "${ROS_APT_SOURCE_VERSION}" ]]; then
  echo "Could not resolve latest ros-apt-source release." >&2
  exit 1
fi

curl -L -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo "${UBUNTU_CODENAME:-${VERSION_CODENAME}}")_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

sudo apt-get update
sudo apt-get install -y \
  ros-jazzy-desktop \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init || true
fi
rosdep update || true

if ! grep -q "source /opt/ros/jazzy/setup.bash" "${HOME}/.bashrc"; then
  echo "source /opt/ros/jazzy/setup.bash" >> "${HOME}/.bashrc"
fi

set +u
source /opt/ros/jazzy/setup.bash
set -u
ros2 --version || true
colcon version-check || true
echo "ROS 2 Jazzy install finished."
