#!/bin/bash
set -eu
cd "$(dirname "$0")/.."
out=${1:?provide a fresh output directory}
shift
mkdir -p "$out"
if (($#==0)); then set -- TARE FUEL FAEP FALCON EPIC; fi
failed=0
for agent in "$@"; do
  if ! .cpu/bin/python -m examples.native_sitl "$agent" "$out/$agent" --mission --steps 18000; then
    failed=1
  fi
done
exit "$failed"
