#!/bin/bash
set -eu
root=${1:-release/cloud/0.1.0}
bash scripts/check_runtime.sh "$root"
.cpu/bin/python - "$root" <<'PY'
from pathlib import Path
import json,sys,numpy as np
from algorithms.cloud_greedy import Cloud
from explab.replay import replay
root=Path(sys.argv[1])
a=replay(np.load(root/'golden/input.npz'),Cloud)
for f in [root/'golden/expected.json',Path('runs/runtime.json')]:
    b=json.loads(f.read_text())
    np.testing.assert_allclose(a,b,atol=1e-6,rtol=0)
    assert np.array_equal(np.sign(a),np.sign(b))
print(len(a),'matched')
PY
