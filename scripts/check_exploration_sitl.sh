#!/bin/bash
# Run fresh simulations serially because they share PX4 instance 7.
set -euo pipefail
cd "$(dirname "$0")/.."
out=${1:-runs/pxsuite-$(date +%s)}
checkpoint=${2:-runs/framework/masked-cpu/model.zip}
mkdir "$out"
.cpu/bin/python scripts/fetch_scenes.py
failure=0
for name in Cloud Frontier GraphPPO NearestFrontier NextView UtilityFrontier GraphGreedy ARiADNE CafeCloud; do
  world=two_rooms
  agent=$name
  case "$name" in
    Cloud) world=library ;;
    CafeCloud) world=cafe; agent=Cloud ;;
    GraphPPO) world=depot ;;
  esac
  if ! .rl/bin/python -m examples.run_sitl --agent "$agent" --world "$world" --checkpoint "$checkpoint" --steps 50 --out "$out/$name" ||
     ! .rl/bin/python -m examples.replay "$out/$name" --checkpoint "$checkpoint"; then
    echo "Failed $name, check $out/$name" >&2
    failure=1
  fi
done
.cpu/bin/python -m examples.sitl_report "$out"
exit "$failure"
