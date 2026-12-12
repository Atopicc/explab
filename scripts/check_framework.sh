#!/bin/bash
# Run from the prepared checkout. Uses simulated sensors only.
set -euo pipefail
cd "$(dirname "$0")/.."
out=${1:-runs/framework-$(date +%s)}
scripts/check_cpu.sh "$out"
scripts/check_gpu.sh "$out/final-gpu"
.rl/bin/python -m pytest -q -m rl
for backend in cpu gpu; do
  count=8
  if [[ $backend == gpu ]]; then count=32; fi
  for mode in plain masked; do
    folder="$out/$backend-train"
    flags=()
    seeds=(200 201 202)
    target="$out/eval-$backend"
    if [[ $mode == masked ]]; then
      folder="$out/masked-$backend"
      flags=(--masked)
      seeds=(300 301 302)
      target="$out/heldout-$backend"
    fi
    .rl/bin/python -m examples.train_graph --backend "$backend" --num-envs "$count" --steps 20000 --seed 1 --macro 2 "${flags[@]}" --out "$folder"
    .rl/bin/python -m examples.eval_graph --checkpoint "$folder/model.zip" --seeds "${seeds[@]}" --out "$target"
  done
done
.rl/bin/python -m examples.check_actor "$out"/{cpu-train,gpu-train,masked-cpu,masked-gpu} | tee "$out/actors.json"
.cpu/bin/python -m examples.framework_results "$out"
manifest="$out/bench/Cloud0/manifest.json"
.cpu/bin/python -m examples.export_sdf "$manifest" "$out/rooms.sdf"
.cpu/bin/python -m pytest -q -m ros
.cpu/bin/python -m examples.run_gazebo "$manifest" --out "$out/gz-cloud"
.rl/bin/python -m examples.run_gazebo "$manifest" --checkpoint "$out/masked-cpu/model.zip" --out "$out/gz-graph"
scripts/check_sitl.sh "$out/sitl" "$out/rooms.sdf"
.cpu/bin/python -m examples.sitl_replay "$out/sitl/bag" "$out/sitl/replay"
