#!/usr/bin/env bash
# Automated end-to-end check of the whole pipeline, with no GUI and no driving.
#
#   ./scripts/test_pipeline.sh
#
# It runs the real stack -- Gazebo, Cartographer, map_saver, Nav2, AMCL -- and
# finishes by sending a genuine NavigateToPose goal.  PASS means the robot
# actually drove itself to the goal.  Takes roughly 8 minutes.
#
# Everything is written to a scratch directory; your maps/ is left alone unless
# you pass --save-map, which copies the freshly built map over maps/map.yaml.
set -u

SAVE_MAP=0
[ "${1:-}" = "--save-map" ] && SAVE_MAP=1

WS="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$(mktemp -d /tmp/tb3-pipeline-test-XXXXXX)"
source "$WS/scripts/env.sh"

PIDS=()
cleanup() {
  echo
  echo "==> cleaning up"
  for p in "${PIDS[@]:-}"; do kill "$p" 2>/dev/null || true; done
  pkill -f cartographer_node           2>/dev/null || true
  pkill -f cartographer_occupancy_grid 2>/dev/null || true
  pkill -f component_container_isolated 2>/dev/null || true
  pkill -f "gz sim"                    2>/dev/null || true
  sleep 2
}
trap cleanup EXIT

step()  { echo; echo "=============== $* ==============="; }
fail()  { echo "FAIL: $*"; exit 1; }

step "0/6  environment"
echo "workspace : $WS"
echo "ROS_DISTRO: $ROS_DISTRO   model: $TURTLEBOT3_MODEL   domain: $ROS_DOMAIN_ID"
echo "scratch   : $OUT"
command -v ros2 >/dev/null || fail "ros2 not on PATH -- did you source install/setup.bash?"
ros2 pkg prefix turtlebot3_gazebo      >/dev/null 2>&1 || fail "turtlebot3_gazebo not built"
ros2 pkg prefix turtlebot3_navigation2 >/dev/null 2>&1 || fail "turtlebot3_navigation2 not built"
ros2 pkg prefix nav2_bringup           >/dev/null 2>&1 || fail "nav2_bringup missing (apt install ros-$ROS_DISTRO-nav2-bringup)"

step "1/6  starting Gazebo"
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py > "$OUT/sim.log" 2>&1 &
PIDS+=($!)
echo "waiting for /scan (up to 120s)..."
timeout 120 ros2 topic echo /scan --once > "$OUT/scan.txt" 2>&1 \
  || fail "no /scan -- see $OUT/sim.log"
echo "OK: lidar publishing"
timeout 60 ros2 topic echo /odom --once > "$OUT/odom.txt" 2>&1 \
  || fail "no /odom -- see $OUT/sim.log"
echo "OK: odometry publishing"

step "2/6  starting Cartographer SLAM"
ros2 launch turtlebot3_cartographer cartographer.launch.py \
  use_sim_time:=True use_rviz:=False > "$OUT/slam.log" 2>&1 &
PIDS+=($!)
# NOTE: /map is published with TRANSIENT_LOCAL durability. A default (volatile)
# subscriber sees nothing at all, which looks exactly like "SLAM is broken".
echo "waiting for /map (up to 90s)..."
timeout 90 ros2 topic echo /map --once \
  --qos-durability transient_local --qos-reliability reliable \
  > "$OUT/map_topic.txt" 2>&1 || fail "no /map -- see $OUT/slam.log"
echo "OK: SLAM publishing a map"

step "3/6  exploring to build the map (~170s)"
timeout 220 python3 "$WS/scripts/explore.py" 170 2>&1 | tail -5 \
  || fail "explore.py failed"
echo "OK: exploration finished"

step "4/6  saving the map"
( cd "$OUT" && timeout 90 ros2 run nav2_map_server map_saver_cli -f map ) \
  > "$OUT/save.log" 2>&1 || fail "map_saver_cli failed -- see $OUT/save.log"
[ -s "$OUT/map.pgm" ] || fail "map.pgm was not written"
[ -s "$OUT/map.yaml" ] || fail "map.yaml was not written"
python3 - "$OUT/map.pgm" <<'PY'
import sys
d = open(sys.argv[1], 'rb').read()
hdr = d[:40].split()
w, h = int(hdr[1]), int(hdr[2])
i = d.index(b'255\n') + 4
px = d[i:]
unknown = sum(1 for v in px if v == 205)
wall = sum(1 for v in px if v == 0)
pct = 100.0 * unknown / len(px)
print(f'OK: map is {w}x{h} px, {wall} wall cells, {pct:.1f}% still unknown')
if wall < 200:
    print('WARNING: very few wall cells -- the map looks empty')
PY

step "5/6  starting Nav2 on the saved map"
# Stop SLAM first: it also publishes /map and the map->odom transform, which
# would fight with the map_server and AMCL.
pkill -f cartographer_node 2>/dev/null || true
pkill -f cartographer_occupancy_grid 2>/dev/null || true
sleep 3
PARAMS="$(ros2 pkg prefix turtlebot3_navigation2)/share/turtlebot3_navigation2/param/${TURTLEBOT3_MODEL}.yaml"
[ -f "$PARAMS" ] || fail "params not found: $PARAMS"
ros2 launch nav2_bringup bringup_launch.py \
  use_sim_time:=True map:="$OUT/map.yaml" params_file:="$PARAMS" \
  > "$OUT/nav2.log" 2>&1 &
PIDS+=($!)
echo "OK: Nav2 launched (log: $OUT/nav2.log)"

step "6/6  localising and navigating to a goal"
# The goal must lie inside the saved map, so derive one from the map's own
# bounds rather than hard-coding coordinates that may fall outside it.
read -r GX GY < <(python3 - "$OUT/map.yaml" "$OUT/map.pgm" <<'PY'
import sys, yaml
m = yaml.safe_load(open(sys.argv[1]))
ox, oy, _ = m['origin']
r = m['resolution']
d = open(sys.argv[2], 'rb').read()
hdr = d[:40].split()
w, h = int(hdr[1]), int(hdr[2])
i = d.index(b'255\n') + 4
px = d[i:]
# Pick the free cell closest to the map centre; PGM rows run top to bottom.
best, bd = None, 1e9
cx, cy = w / 2.0, h / 2.0
for yy in range(0, h, 2):
    for xx in range(0, w, 2):
        if px[yy * w + xx] != 254:
            continue
        dd = (xx - cx) ** 2 + (yy - cy) ** 2
        if dd < bd:
            bd, best = dd, (xx, yy)
xx, yy = best
print(f'{ox + xx * r:.3f} {oy + (h - 1 - yy) * r:.3f}')
PY
)
echo "chosen goal inside the map: x=$GX y=$GY"
timeout 420 python3 "$WS/scripts/nav_goal_test.py" "$GX" "$GY" 2>&1 | grep -v '^\[' 
RC=${PIPESTATUS[0]}

echo
if [ "$RC" -eq 0 ]; then
  if [ "$SAVE_MAP" = "1" ]; then
    cp "$OUT/map.pgm" "$WS/maps/map.pgm"
    sed 's|^image:.*|image: map.pgm|' "$OUT/map.yaml" > "$WS/maps/map.yaml"
    echo "saved the new map into $WS/maps/"
  fi
  echo "================================================"
  echo " PASS - the robot navigated autonomously."
  echo "================================================"
  exit 0
fi
echo "================================================"
echo " FAIL - navigation did not succeed (rc=$RC)"
echo " logs: $OUT"
echo "================================================"
exit 1
