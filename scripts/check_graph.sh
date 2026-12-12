#!/bin/bash
set -eu
root=$2
if ! test -d "$root"; then
 .gpu/bin/python -m examples.export_cloud "$root"
 .rl/bin/python -m examples.export_graph "$1" "$root"
fi
.rt/bin/python -m pip install --no-deps --force-reinstall "$root"/packages/*.whl
.rt/bin/python -I -m explab_runtime.run_graph "$root" > "$1/runtime.json"
.cpu/bin/python - "$root" "$1" <<'PY'
from pathlib import Path
import json,numpy as np,sys
a,b=[np.asarray(json.loads(p.read_text())) for p in (Path(sys.argv[1])/'golden/expected.json',Path(sys.argv[2])/'runtime.json')]
np.testing.assert_allclose(a,b,atol=1e-4,rtol=1e-4)
np.testing.assert_array_equal(a[:,163:165],b[:,163:165])
print(len(a),'actions matched, max absolute error',abs(a-b).max())
PY
