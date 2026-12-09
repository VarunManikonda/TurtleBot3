#!/usr/bin/env bash
# STEP 5 - autonomous navigation on the saved map (Nav2 + AMCL + RViz).
#   ./scripts/5_navigate.sh             # uses maps/map.yaml
#   ./scripts/5_navigate.sh maps/my_house.yaml
set -e
source "$(dirname "$0")/env.sh"
WS="$(cd "$(dirname "$0")/.." && pwd)"
MAP="${1:-$WS/maps/map.yaml}"
[ -f "$MAP" ] || { echo "map not found: $MAP"; exit 1; }
echo "==> Nav2 with map: $MAP"
exec ros2 launch turtlebot3_navigation2 navigation2.launch.py \
  use_sim_time:=True map:="$MAP"
