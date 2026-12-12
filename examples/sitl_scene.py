"""Project static model collision primitives into identical EXPLAB and Gazebo scenes."""

from xml.etree import ElementTree as ET

import numpy as np
from explab_framework.sim import World

from scripts.fetch_scenes import asset

from .export_sdf import scene


def parts(name, xyz):
    model = ET.fromstring(asset(name)).find("model")

    def offset(el):
        pose = np.fromstring(el.findtext("pose", "0 0 0 0 0 0"), sep=" ")
        if len(pose) != 6 or pose[3:].any():
            raise ValueError("expected unrotated boxes")
        return pose[:3]

    for link in model.findall("link"):
        for col in link.findall("collision"):
            center = offset(model) + offset(link) + offset(col) + xyz
            half = np.fromstring(col.findtext("geometry/box/size"), sep=" ") / 2
            yield [center - half, center + half]


class Cafe(World):
    size = np.array([10.0, 24.0, 3.0])


def build(name, seed):
    if name not in ("library", "depot", "cafe"):
        return World(name, seed)
    w = (Cafe if name == "cafe" else World)("empty", seed)
    w.name = name
    boxes = []
    if name == "cafe":
        # Set the original floor flush with the EXPLAB floor, avoiding duplicate surfaces.
        boxes = list(parts("cafe", [5.25, 11.5, -0.1898]))[1:]
    elif name == "library":
        for x, y in [(2, 1), (3, 3.5), (4, 1), (5, 3.5)]:
            for z in [0, 1.2]:
                boxes.extend(parts("bookshelf", [x, y, z]))
    else:
        for x, y, h in [(2, 0.7, 6), (3, 3, 7), (4.5, 1.3, 5), (5, 3.3, 3)]:
            for i in range(h):
                for dx in (0, 0.5):
                    boxes.extend(parts("cardboard_box", [x + dx, y, 0.3 * i]))
    w.mesh = np.concatenate([boxes, w.mesh])
    w.padded = w.mesh + np.array([[-0.25], [0.25]])
    return w


def export(w, out):
    tree = scene(w.mesh)
    for link in tree.findall("world/model/link")[:-6]:
        mat = ET.SubElement(link.find("visual"), "material")
        for key in ["ambient", "diffuse"]:
            ET.SubElement(mat, key).text = "0.62 0.35 0.15 1"
    ET.ElementTree(tree).write(out)
