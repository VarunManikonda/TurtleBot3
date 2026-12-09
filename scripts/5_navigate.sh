#!/usr/bin/env bash
# STEP 5 - autonomous navigation on the saved map (Nav2 + AMCL + RViz).
#
#   ./scripts/5_navigate.sh                      # maps/map.yaml, set pose yourself in RViz
#   ./scripts/5_navigate.sh --auto-pose          # also sets the initial pose for you
#   ./scripts/5_navigate.sh maps/my_house.yaml   # a different map
#
# WHY --auto-pose EXISTS
#   Nav2's global_costmap will not activate until the map->base_link transform
#   exists, and AMCL only publishes that transform once it has an initial pose.
#   Miss that window and lifecycle_manager_navigation aborts bringup, leaving
#   bt_navigator inactive -- every goal is then rejected with "Action server is
#   inactive", even if you set the pose afterwards.  Setting the pose promptly
#   avoids the whole problem; in RViz, click 2D Pose Estimate without dawdling.
set -e
source "$(dirname "$0")/env.sh"
WS="$(cd "$(dirname "$0")/.." && pwd)"

AUTO_POSE=0
MAP=""
for arg in "$@"; do
  case "$arg" in
    --auto-pose) AUTO_POSE=1 ;;
    *)           MAP="$arg" ;;
  esac
done
MAP="${MAP:-$WS/maps/map.yaml}"
[ -f "$MAP" ] || { echo "map not found: $MAP"; exit 1; }
MAP="$(cd "$(dirname "$MAP")" && pwd)/$(basename "$MAP")"   # Nav2 needs an absolute path

if [ "$AUTO_POSE" = "1" ]; then
  echo "==> will set the initial pose automatically once Nav2 is up"
  ( sleep 8; python3 "$WS/scripts/set_initial_pose.py" ) &
fi

echo "==> Nav2 with map: $MAP"
exec ros2 launch turtlebot3_navigation2 navigation2.launch.py \
  use_sim_time:=True map:="$MAP"
