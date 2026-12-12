#!/bin/bash
# Run all five ROS planners on fresh X500 instances, then validate the captures.
set -euo pipefail
cd "$(dirname "$0")/.."
out=${1:-runs/office-$(date +%s)}
steps=${2:-100}
mkdir -p "$(dirname "$out")"
mkdir "$out"
.cpu/bin/python scripts/fetch_scenes.py
verified=()
failed=0
for name in TARE FUEL FAEP FALCON EPIC; do
 if .cpu/bin/python -m examples.run_sitl --agent "$name" --world office --steps "$steps" --out "$out/$name"; then
  verified+=("$out/$name")
 else
  echo "Failed $name, see $out/$name" >&2
  failed=1
 fi
done
if (( ${#verified[@]} )); then
 .cpu/bin/python -m examples.native_report "$out" "${verified[@]}"
fi
exit "$failed"
