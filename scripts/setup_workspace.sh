#!/usr/bin/env bash
# One-shot setup: install every dependency and build the workspace.
# Target platform: Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic
#
#   ./scripts/setup_workspace.sh
set -e

WS="$(cd "$(dirname "$0")/.." && pwd)"
ROS_DISTRO="${ROS_DISTRO:-jazzy}"

echo "==> Workspace: $WS   (ROS 2 $ROS_DISTRO)"

# ---------------------------------------------------------------- 1. apt deps
echo "==> Installing apt dependencies"
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool \
  git \
  "ros-$ROS_DISTRO-gazebo-"* 2>/dev/null || true

sudo apt install -y \
  "ros-$ROS_DISTRO-navigation2" \
  "ros-$ROS_DISTRO-nav2-bringup" \
  "ros-$ROS_DISTRO-nav2-simple-commander" \
  "ros-$ROS_DISTRO-nav2-map-server" \
  "ros-$ROS_DISTRO-cartographer" \
  "ros-$ROS_DISTRO-cartographer-ros" \
  "ros-$ROS_DISTRO-slam-toolbox" \
  "ros-$ROS_DISTRO-ros-gz" \
  "ros-$ROS_DISTRO-ros-gz-sim" \
  "ros-$ROS_DISTRO-ros-gz-bridge" \
  "ros-$ROS_DISTRO-rviz2" \
  "ros-$ROS_DISTRO-teleop-twist-keyboard" \
  "ros-$ROS_DISTRO-dynamixel-sdk" \
  "ros-$ROS_DISTRO-hls-lfcd-lds-driver"

# ------------------------------------------------- 2. clone upstream TB3 repos
echo "==> Cloning TurtleBot3 sources into $WS/src"
mkdir -p "$WS/src"
cd "$WS/src"
clone () {  # clone <repo-url> <dir> <branch>
  if [ -d "$2/.git" ]; then
    echo "    $2 already present, skipping"
  else
    git clone -b "$3" "$1" "$2"
  fi
}
clone https://github.com/ROBOTIS-GIT/DynamixelSDK.git          DynamixelSDK          "$ROS_DISTRO"
clone https://github.com/ROBOTIS-GIT/turtlebot3_msgs.git       turtlebot3_msgs       "$ROS_DISTRO"
clone https://github.com/ROBOTIS-GIT/turtlebot3.git            turtlebot3            "$ROS_DISTRO"
clone https://github.com/ROBOTIS-GIT/turtlebot3_simulations.git turtlebot3_simulations "$ROS_DISTRO"

# --------------------------------------------------------------- 3. rosdep
echo "==> Resolving dependencies with rosdep"
sudo rosdep init 2>/dev/null || true
rosdep update
cd "$WS"
rosdep install --from-paths src --ignore-src -r -y || true

# --------------------------------------------------------------- 4. build
echo "==> Building with colcon"
# shellcheck disable=SC1090
source "/opt/ros/$ROS_DISTRO/setup.bash"
colcon build --symlink-install

# --------------------------------------------------------------- 5. shell env
echo "==> Appending environment to ~/.bashrc (if not already there)"
grep -qF "$WS/install/setup.bash" ~/.bashrc || cat >> ~/.bashrc <<BASHRC

# --- TurtleBot3 workspace ---
source /opt/ros/$ROS_DISTRO/setup.bash
source $WS/install/setup.bash
export ROS_DOMAIN_ID=30
export TURTLEBOT3_MODEL=burger
export GZ_VERSION=harmonic
BASHRC

echo
echo "==> Done. Open a new terminal (or 'source ~/.bashrc') and run:"
echo "    ./scripts/1_bringup_sim.sh"
