#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
out=${1:-runs/check-cpu-$(date +%s)}
mkdir "$out"
.cpu/bin/python -m pytest -q -m 'not gpu and not rl and not ros and not sitl' --junitxml="$out/tests.xml" | tee "$out/test.log"
.cpu/bin/python -m examples.benchmark --out "$out/bench" | tee "$out/episodes.log"
for agent in Cloud Frontier; do
 .cpu/bin/python -m examples.replay "$out/bench/${agent}0" | tee "$out/$agent.log"
done
.cpu/bin/python - "$out" <<'PY'
import csv,sys
rows=list(csv.DictReader(open(sys.argv[1]+'/bench/episodes.csv')))
assert len(rows)==6
for r in rows:
    assert float(r['distance'])>0 and float(r['initial'])<float(r['reachable_free_coverage'])<=1 and r['collision']=='False', r
PY
