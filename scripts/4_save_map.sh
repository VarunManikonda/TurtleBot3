#!/usr/bin/env bash
# STEP 4 - save the map SLAM has built so far into maps/.
#   ./scripts/4_save_map.sh             # -> maps/map.pgm + maps/map.yaml
#   ./scripts/4_save_map.sh my_house    # -> maps/my_house.pgm + maps/my_house.yaml
set -e
source "$(dirname "$0")/env.sh"
WS="$(cd "$(dirname "$0")/.." && pwd)"
NAME="${1:-map}"
mkdir -p "$WS/maps"
cd "$WS/maps"
ros2 run nav2_map_server map_saver_cli -f "$NAME"
echo "==> Saved $WS/maps/$NAME.pgm and $WS/maps/$NAME.yaml"
