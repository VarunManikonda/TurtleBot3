#!/usr/bin/env bash
# STEP 2 - start SLAM + RViz so the map builds while you drive.
#   ./scripts/2_slam.sh                 # Cartographer (default)
#   ./scripts/2_slam.sh slam_toolbox    # slam_toolbox instead
set -e
source "$(dirname "$0")/env.sh"
case "${1:-cartographer}" in
  cartographer)
    exec ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True ;;
  slam_toolbox)
    exec ros2 launch slam_toolbox online_async_launch.py use_sim_time:=True ;;
  *) echo "unknown SLAM backend (use: cartographer | slam_toolbox)"; exit 1 ;;
esac
