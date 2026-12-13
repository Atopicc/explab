#!/bin/bash
# Feed a recorded Gazebo stream to each installed Jazzy planner.
set -euo pipefail
cd "$(dirname "$0")/.."
out=${1:?provide a fresh output directory}
source_dir=${2:-runs/office-final}
mkdir -p "$(dirname "$out")"
mkdir "$out"
export EXPLAB_INSTANCE=${EXPLAB_INSTANCE:-5}
scripts/ros2_env.sh ros2 pkg executables explab_planners > "$out/executables.txt"
for message in PositionCommand PolyTraj Bspline TakeoffLand; do
  scripts/ros2_env.sh ros2 interface show "explab_planners/msg/$message" > "$out/$message.txt"
done
failed=0
for agent in TARE EPIC FAEP FALCON FUEL; do
  src="$source_dir/$agent"
  if [[ $agent == FUEL && -f $source_dir/FUEL-braked/summary.json ]]; then
    src="$source_dir/FUEL-braked"
  fi
  if ! .cpu/bin/python scripts/check_ros2.py "$src" "$out/$agent"; then
    failed=1
  fi
done
exit "$failed"
