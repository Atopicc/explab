#!/bin/bash
# Prepared environments only. Keep each ROS trial isolated and fail on lost planners.
set -euo pipefail
cd "$(dirname "$0")/.."
out=${1:-runs/papers-$(date +%s)}
mkdir "$out"
.cpu/bin/python -m pytest -q tests/test_research.py
.cpu/bin/python -m examples.frontier_suite --out "$out/frontier-final"
for agent in NearestFrontier UtilityFrontier NextView; do
 .cpu/bin/python -m examples.replay "$out/frontier-final/${agent}0"
done
for map in 1 2 3; do
 .rl/bin/python -m examples.ariadne --map "$map" --out "$out/ariadne-$map"
done
manifest="$out/frontier-final/Frontier0/manifest.json"
.cpu/bin/python -m examples.paper_scene "$manifest" --paper FAEP
scripts/run_paper.sh FAEP "$out/faep" --common
.cpu/bin/python -m examples.fuel_evaluate "$out/faep/native.bag" "$manifest" "$out/faep/score" --paper FAEP
for paper in TARE FALCON; do
 for seed in 0 1 2; do
  scripts/research_ros.sh "$paper" "$out/${paper,,}-$seed" --seed "$seed" --seconds 30
 done
done
.cpu/bin/python -m examples.research_plot "$out"
