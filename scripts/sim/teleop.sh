#!/usr/bin/env bash
set -euo pipefail
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$repo_root"
exec docker compose -f compose.sim.yaml exec sim bash -c \
  'source /opt/ros/jazzy/setup.bash; source /opt/slam_ws/install/setup.bash; exec ros2 run sanehal_sim keyboard_teleop.py "$@"' \
  bash "$@"
