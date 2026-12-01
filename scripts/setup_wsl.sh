#!/usr/bin/env bash
# One-time environment setup for WSL2 Ubuntu 26.04 (resolute) / 24.04 (noble).
# Run once:  bash scripts/setup_wsl.sh      (asks for your sudo password)
set -euo pipefail

. /etc/os-release
CODENAME=${UBUNTU_CODENAME:-$VERSION_CODENAME}
case "$CODENAME" in
  resolute) ROS_DISTRO_DEFAULT=lyrical ;;
  noble)    ROS_DISTRO_DEFAULT=jazzy ;;
  *) echo "Unsupported Ubuntu codename: $CODENAME"; exit 1 ;;
esac
ROS_DISTRO=${ROS_DISTRO:-$ROS_DISTRO_DEFAULT}
RENODE_VERSION=${RENODE_VERSION:-1.17.1}
echo ">> Ubuntu $CODENAME, ROS 2 $ROS_DISTRO, Renode $RENODE_VERSION"

sudo apt-get update
sudo apt-get install -y \
  build-essential cmake ninja-build gdb gdb-multiarch pkg-config curl \
  libeigen3-dev libgtest-dev \
  gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib binutils-arm-none-eabi \
  python3-numpy python3-matplotlib python3-venv python3-pip

# ---- ROS 2 ----
if [ ! -f /etc/apt/sources.list.d/ros2.sources ] && [ ! -f /etc/apt/sources.list.d/ros2.list ]; then
  sudo apt-get install -y software-properties-common
  sudo add-apt-repository -y universe
  V=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F tag_name | awk -F\" '{print $4}')
  curl -L -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${V}/ros2-apt-source_${V}.${CODENAME}_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb
  sudo apt-get update
fi
sudo apt-get install -y ros-${ROS_DISTRO}-desktop ros-dev-tools ros-${ROS_DISTRO}-foxglove-bridge

# ---- Renode (.deb pulls its own runtime deps) ----
if ! command -v renode >/dev/null; then
  curl -L -o /tmp/renode.deb \
    "https://github.com/renode/renode/releases/download/v${RENODE_VERSION}/renode_${RENODE_VERSION}_amd64.deb"
  sudo apt-get install -y /tmp/renode.deb
fi

# ---- shell setup ----
LINE="source /opt/ros/${ROS_DISTRO}/setup.bash"
grep -qxF "$LINE" ~/.bashrc || echo "$LINE" >> ~/.bashrc

# Conda's Python breaks ROS 2 (rclpy is built for system python3).
if command -v conda >/dev/null; then
  conda config --set auto_activate_base false || true
  echo ">> Disabled conda base auto-activation (ROS 2 needs system python). Use 'conda activate' manually if needed."
fi

echo ">> Done. Open a NEW terminal, then run: bash scripts/check_env.sh"
