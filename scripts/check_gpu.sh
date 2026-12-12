#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
out=${1:-runs/check-gpu-$(date +%s)}
mkdir "$out"
if ! .gpu/bin/python -c 'import warp as w; raise SystemExit(not w.is_cuda_available())'; then
 echo "CUDA unavailable" | tee "$out/skip.log"
 exit 77
fi
.gpu/bin/python -m pytest -q -m gpu --junitxml="$out/tests.xml" | tee "$out/test.log"
.gpu/bin/python -m examples.profile_sim --backend gpu --out "$out/gpu" | tee "$out/gpu.log"
.cpu/bin/python -m examples.profile_sim --backend cpu --num-envs 32 --out "$out/cpu" | tee "$out/cpu.log"
