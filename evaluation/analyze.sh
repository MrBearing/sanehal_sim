#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=${1:?Usage: analyze.sh ROOT RUN_NAME...}
shift
if (( $# == 0 )); then
  echo 'Pass one or more run directory names' >&2
  exit 2
fi
docker run --rm --network none --user "$(id -u):$(id -g)" \
  -e OPENBLAS_NUM_THREADS=1 -v "$here:/evaluation:ro" -v "$(realpath "$root"):/data:ro" \
  -w /data sanehal-sim:eval python3 /evaluation/analyze.py "$@"
