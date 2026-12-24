#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
files=(-f compose.sim.yaml)
if [[ -f ../sanehal/sanehal_vehicle_description/package.xml ]]; then
  files+=(-f compose.sim.workspace.yaml)
fi
docker compose "${files[@]}" -f evaluation/compose.yaml build
docker build -t sanehal-sim:eval -f evaluation/Dockerfile evaluation
