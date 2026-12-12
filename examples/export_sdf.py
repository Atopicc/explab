import argparse
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np


def scene(boxes):
    sdf = ET.Element("sdf", version="1.9")
    world = ET.SubElement(sdf, "world", name="explab")
    model = ET.SubElement(world, "model", name="room")
    ET.SubElement(model, "static").text = "true"
    for i, (lo, hi) in enumerate(boxes):
        link = ET.SubElement(model, "link", name=f"box_{i}")
        ET.SubElement(link, "pose").text = " ".join(map(str, (lo + hi) / 2)) + " 0 0 0"
        for part in ("visual", "collision"):
            geom = ET.SubElement(ET.SubElement(link, part, name=part), "geometry")
            ET.SubElement(ET.SubElement(geom, "box"), "size").text = " ".join(
                map(str, hi - lo)
            )
    ET.indent(sdf)
    return sdf


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("manifest", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    root = scene(np.array(json.loads(args.manifest.read_text())["boxes"]))
    with args.output.open("xb") as f:
        ET.ElementTree(root).write(f)
