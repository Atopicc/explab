import hashlib
import json
import sys
from importlib.metadata import version
from pathlib import Path

import numpy as np
from explab.replay import replay


def validate(root, algorithm="cloud"):
    m = json.loads((root / "manifest.json").read_text())
    if (
        m["schema_version"] != 1
        or m["algorithm"] != algorithm
        or m["version"] != "0.1.0"
    ):
        raise ValueError("schema")
    for dep in m["dependencies"]:
        if version(dep) != m["version"] and dep.startswith("explab"):
            raise ValueError(dep)
    paths = {
        str(f.relative_to(root))
        for f in root.rglob("*")
        if f.is_file() and f != root / "manifest.json"
    }
    if (
        set(m["sha256"]) != paths
        or not {"params.json", "golden/input.npz", "golden/expected.json"} <= paths
    ):
        raise ValueError("incomplete")
    for path, digest in m["sha256"].items():
        if hashlib.sha256((root / path).read_bytes()).hexdigest() != digest:
            raise ValueError(path)
    return root


if __name__ == "__main__":
    root = validate(Path(sys.argv[1]))
    from cloud_greedy import Cloud

    print(json.dumps(replay(np.load(root / "golden/input.npz"), Cloud)))
