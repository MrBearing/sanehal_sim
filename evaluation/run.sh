#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
case_name=${1:?Usage: run.sh CASE OUTPUT_DIR [stationary_seconds]}
output=${2:?Missing output directory}
static=${3:-0}
hz=10
args=()
case "$case_name" in
  legacy) args=(legacy_map:=true) ;;
  baseline) ;;
  hz5) hz=5; args=(lidar_hz:=5) ;;
  imu) args=(imu_noise:=true) ;;
  range) args=(range_sigma:=0.01) ;;
  loss) hz=8; args=(drop_every:=5) ;;
  ramp) args=(world:=/results/world.sdf) ;;
  *) echo "Unknown case: $case_name" >&2; exit 2 ;;
esac
mkdir "$output"
docker run --rm --init --network none --shm-size=1g --memory=4g \
  --user "$(id -u):$(id -g)" -e HOME=/tmp -e LP_NUM_THREADS=2 \
  -e LIBGL_ALWAYS_SOFTWARE=1 -e ROS_DOMAIN_ID=101 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -e CASE="$case_name" -e STATIC_SECONDS="$static" -e CLOUD_HZ="$hz" \
  -v "$here:/evaluation:ro" -v "$(realpath "$output"):/results" \
  sanehal-sim:eval bash /evaluation/session.sh "${args[@]}" | tee "$output/console.log"
