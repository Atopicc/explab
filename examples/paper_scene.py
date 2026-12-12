"""Export box faces to PCD, plus FUEL launch copies with matching ENU bounds."""

import argparse
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np


def surface(boxes, resolution=0.05):
    parts = []
    for lo, hi in boxes:
        shape = np.ceil((hi - lo) / resolution).astype(int)
        axes = [np.linspace(a, b, n + 1) for a, b, n in zip(lo, hi, shape)]
        for k in range(3):
            samples = axes.copy()
            samples[k] = [lo[k], hi[k]]
            parts.append(
                np.stack(np.meshgrid(*samples, indexing="ij"), -1).reshape(-1, 3)
            )
    return np.unique(np.concatenate(parts).astype("<f4"), axis=0)


def export(manifest, ws):
    boxes = np.array(manifest["boxes"])
    xyz = surface(boxes)
    scene = ws / "src/fuel_planner/exploration_manager/launch"
    with (scene / "common.pcd").open("wb") as f:
        f.write(
            f"VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {len(xyz)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(xyz)}\nDATA binary\n".encode()
        )
        f.write(xyz.tobytes())
    sim = ET.parse(scene / "simulator.xml")
    sim.find(".//node[@name='map_pub']").set(
        "args", "$(find exploration_manager)/launch/common.pcd"
    )
    sim.write(scene / "common.xml")
    launch = ET.parse(scene / "exploration.launch")
    for i, axis in enumerate("xyz"):
        for prefix, values in [
            ("init_", manifest["start"]),
            ("box_min_", [0, 0, 0]),
            ("box_max_", [6, 4, 3]),
        ]:
            launch.find(f".//arg[@name='{prefix}{axis}']").set("value", str(values[i]))
    for inc in launch.iter("include"):
        inc.set("file", inc.get("file").replace("simulator.xml", "common.xml"))
    launch.write(scene / "common.launch")
    print(len(xyz), "points")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("manifest", type=Path)
    args = parser.parse_args()
    export(json.loads(args.manifest.read_text()), Path(".deps/FUEL-ws"))
