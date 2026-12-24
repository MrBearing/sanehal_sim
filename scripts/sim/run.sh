#!/usr/bin/env bash
# Run the self-contained simulator; X11 credentials are scoped to this session.
set -euo pipefail
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$repo_root"
compose_args=(-f compose.sim.yaml)
if [[ -f ../sanehal/sanehal_vehicle_description/package.xml ]]; then
  echo "Building with ../sanehal/sanehal_vehicle_description"
  compose_args+=(-f compose.sim.workspace.yaml)
else
  echo "Building with the pinned vehicle model from vehicle.repos"
fi
case "${1:---headless}" in
  --headless) ;;
  --gui)
    : "${DISPLAY:?GUI mode requires an X11 or XWayland DISPLAY}"
    command -v xauth >/dev/null || { echo 'Install xauth for GUI mode.' >&2; exit 1; }
    sim_auth_dir="$(mktemp -d)"
    trap 'rm -rf -- "$sim_auth_dir"' EXIT
    export SIM_XAUTHORITY="$sim_auth_dir/Xauthority"
    touch "$SIM_XAUTHORITY"
    xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$SIM_XAUTHORITY" nmerge -
    if [[ -z "$(xauth -f "$SIM_XAUTHORITY" list)" ]]; then
      echo 'No X11 cookie found for DISPLAY; check XAUTHORITY.' >&2
      exit 1
    fi
    compose_args+=(-f compose.sim.x11.yaml)
    ;;
  *) echo "Usage: $0 [--headless|--gui]" >&2; exit 2 ;;
esac
docker compose "${compose_args[@]}" up --build --abort-on-container-exit
