#!/usr/bin/env bash
# Install only the shared description, leaving robot and operator packages out.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
src=${1:?Usage: fetch_vehicle.sh WORKSPACE_SRC}
mkdir -p "$src"
destination="$src/sanehal_vehicle_description"
if [[ -e "$destination" || -L "$destination" ]]; then
  echo "Refusing to overwrite $destination" >&2
  exit 1
fi
if [[ -f "$src/sanehal/sanehal_vehicle_description/package.xml" ]]; then
  echo "Using the vehicle description already present in $src/sanehal"
  exit 0
fi
tmp="$(mktemp -d)"
trap 'rm -r -- "$tmp"' EXIT
python3 "$root/docker/sim/fetch_sources.py" "$root/vehicle.repos" "$tmp"
mv -T "$tmp/sanehal/sanehal_vehicle_description" "$destination"
