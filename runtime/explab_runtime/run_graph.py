import json
import sys
from pathlib import Path

import numpy as np

from .run_cloud import validate

if __name__ == "__main__":
    root = validate(Path(sys.argv[1]), "graph")
    from graph import numpy_actor, trace

    schema = json.loads((root / "params.json").read_text())
    if schema["shape"] != [18, 8] or schema["actions"] != 19 or schema["schema"] != 1:
        raise ValueError("invalid policy schema")
    actor = numpy_actor(dict(np.load(root / "model/actor.npz")))
    data = dict(np.load(root / "golden/input.npz"))
    result = trace(data, actor)
    data["ranges"][0, 0] = np.nan
    try:
        trace(data, actor)
    except ValueError:
        pass
    else:
        raise RuntimeError("invalid input accepted")
    print(json.dumps(result.tolist()))
