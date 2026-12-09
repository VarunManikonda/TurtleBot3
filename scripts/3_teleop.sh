#!/usr/bin/env bash
# STEP 3 - drive the robot by keyboard to cover the whole area.
# Keys: w forward  x back  a left  d right  s stop.  Needs this terminal focused.
set -e
source "$(dirname "$0")/env.sh"
exec ros2 run turtlebot3_teleop teleop_keyboard
