#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
out=${1:?Supply a new output directory}
device=${2:-cpu}
case "$device" in
  cpu) py=.deps/topology-cpu/bin/python ;;
  cuda) py=.deps/topology-cu130/bin/python ;;
  *) exit 2 ;;
esac
mkdir -p "$(dirname "$out")"
mkdir "$out"
for method in ariadne large marvel ir2; do
  "$py" -m examples.topology train "$method" --out "$out/$method" \
    --device "$device" --steps 3 --batch 2 --warmup 2 --map-count 1
  "$py" -m examples.topology eval "$method" --out "$out/$method-eval" \
    --checkpoint "$out/$method/checkpoint.pt" --steps 3 --map-offset 20
  "$py" - "$out/$method" <<'PY'
import json
from pathlib import Path
import sys

run = Path(sys.argv[1])
train = json.loads((run / "summary.json").read_text())
test = json.loads((run.with_name(run.name + "-eval") / "summary.json").read_text())
if train["new_updates"] != (4 if run.name == "marvel" else 8) or test["new_updates"]:
    raise SystemExit("Unexpected optimizer count")
for result in (train, test):
    if not 0 <= result["mean_free_fraction"] <= 1:
        raise SystemExit("Invalid coverage")
PY
done
