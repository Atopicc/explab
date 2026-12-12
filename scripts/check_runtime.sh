#!/bin/bash
set -eu
root=${1:-release/cloud/0.1.0}
if ! test -d "$root"; then .cpu/bin/python -m examples.export_cloud "$root"; fi
.rt/bin/python -m pip install --no-deps --force-reinstall "$root"/packages/*.whl
.rt/bin/python -m pip check
.rt/bin/python -I -m explab_runtime.run_cloud "$root" > runs/runtime.json
.rt/bin/python -I - "$root" <<'PY'
from explab_runtime.run_cloud import validate
from pathlib import Path
import json,tempfile,shutil,sys,importlib.util
assert all(importlib.util.find_spec(x) is None for x in ['explab_framework','torch','gymnasium','stable_baselines3','warp','scipy'])
with tempfile.TemporaryDirectory() as d:
    p=Path(d)/'bad'
    shutil.copytree(sys.argv[1],p)
    file=p/'manifest.json'
    orig=json.loads(file.read_text())
    for change in [dict(schema_version=2),dict(dependencies=['explab-nonexistent']),{}]:
        file.write_text(json.dumps(orig|change))
        if not change: (p/'params.json').write_text('corrupted')
        try: validate(p)
        except (ValueError,ModuleNotFoundError): continue
        raise AssertionError(change)
PY
