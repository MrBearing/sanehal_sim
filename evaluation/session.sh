#!/usr/bin/env bash
set -eo pipefail
python3 /evaluation/world.py "$(ros2 pkg prefix --share sanehal_sim)/worlds/slam_test.sdf" "$CASE"
export DISPLAY=:97
Xvfb "$DISPLAY" -screen 0 1024x768x24 -nolisten tcp >/results/display.log 2>&1 &
ros2 launch sanehal_slam3d sim_fastlio.launch.py rviz:=true \
  "gz_args:=-r -s --headless-rendering --seed 42" "$@" >/results/launch.log 2>&1 &
launch_pid=$!
trap 'kill -INT "$launch_pid" 2>/dev/null || true' EXIT
python3 /evaluation/record.py
