#!/usr/bin/env bash
# Installs ROS 2 Jazzy and Gazebo Harmonic on Ubuntu 24.04 (also inside WSL 2).
# Follows https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
# Run as root:  sudo bash tools/install_ubuntu.sh
set -euo pipefail

. /etc/os-release
if [ "${VERSION_CODENAME}" != "noble" ]; then
    echo "This script is for Ubuntu 24.04 (noble); this is ${PRETTY_NAME}." >&2
    exit 1
fi
if [ "$(id -u)" -ne 0 ]; then
    echo "Please run it with sudo." >&2
    exit 1
fi

export DEBIAN_FRONTEND=noninteractive
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin

apt-get update -q
apt-get install -yq curl software-properties-common locales
locale-gen en_US.UTF-8
add-apt-repository -y universe

# The package source of ROS 2 (keys and list are kept up to date by the package itself).
if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
    release=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
              | grep -F '"tag_name"' | cut -d '"' -f 4)
    folder=$(mktemp -d)
    curl -fsSL -o "$folder/ros2-apt-source.deb" \
        "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${release}/ros2-apt-source_${release}.noble_all.deb"
    dpkg -i "$folder/ros2-apt-source.deb"
    rm -r "$folder"
fi

apt-get update -q
apt-get install -yq \
    ros-jazzy-desktop \
    ros-jazzy-ros-gz \
    ros-dev-tools \
    ros-jazzy-foxglove-bridge \
    python3-numpy python3-yaml python3-pytest \
    mesa-utils

echo "Done. Open a new terminal and run:  source /opt/ros/jazzy/setup.bash"
