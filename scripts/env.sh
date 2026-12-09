#!/usr/bin/env bash
# Sourced by every other script in this folder. Not meant to be run directly.
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_DISTRO="${ROS_DISTRO:-jazzy}"
export TURTLEBOT3_MODEL="${TURTLEBOT3_MODEL:-burger}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
export GZ_VERSION="${GZ_VERSION:-harmonic}"
# shellcheck disable=SC1090,SC1091
source "/opt/ros/$ROS_DISTRO/setup.bash"
source "$WS/install/setup.bash"
