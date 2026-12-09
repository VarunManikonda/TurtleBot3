#!/usr/bin/env bash
# STEP 6 (optional) - send one navigation goal from the command line
# instead of clicking "Nav2 Goal" in RViz.
#   ./scripts/6_send_goal.sh 1.6 -0.5           # x y
#   ./scripts/6_send_goal.sh 1.6 -0.5 1.57      # x y yaw(rad)
set -e
source "$(dirname "$0")/env.sh"
X="${1:?usage: 6_send_goal.sh X Y [YAW]}"
Y="${2:?usage: 6_send_goal.sh X Y [YAW]}"
YAW="${3:-0.0}"
QZ=$(python3 -c "import math,sys; print(math.sin(float(sys.argv[1])/2))" "$YAW")
QW=$(python3 -c "import math,sys; print(math.cos(float(sys.argv[1])/2))" "$YAW")
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
"{pose: {header: {frame_id: map}, pose: {position: {x: $X, y: $Y, z: 0.0}, \
orientation: {x: 0.0, y: 0.0, z: $QZ, w: $QW}}}}" --feedback
