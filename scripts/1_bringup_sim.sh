#!/usr/bin/env bash
# STEP 1 - start Gazebo with the robot in it.  Leave this terminal running.
#   ./scripts/1_bringup_sim.sh          # TurtleBot3 world (default)
#   ./scripts/1_bringup_sim.sh house    # TurtleBot3 house
set -e
source "$(dirname "$0")/env.sh"
WORLD="${1:-world}"
case "$WORLD" in
  world|sandbox) LAUNCH=turtlebot3_world.launch.py ;;
  house)         LAUNCH=turtlebot3_house.launch.py ;;
  empty)         LAUNCH=empty_world.launch.py ;;
  *) echo "unknown world '$WORLD' (use: world | house | empty)"; exit 1 ;;
esac
echo "==> Gazebo: $LAUNCH   model=$TURTLEBOT3_MODEL"
exec ros2 launch turtlebot3_gazebo "$LAUNCH"
