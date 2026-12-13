"""Extract a flight-height floor plan from the pinned Willow Garage mesh."""

from xml.etree import ElementTree as ET

import numpy as np
from explab_framework.sim import World
from PIL import Image, ImageDraw

from scripts.fetch_scenes import asset

START = np.array([22.0, 29.0, 1.5])
OFFSET = np.array([30.0, 23.0, 0.0])


def raster():
    tree = ET.fromstring(asset("office"))
    scale = float(tree.find("{*}asset/{*}unit").get("meter"))
    img = Image.new("L", (600, 470))
    draw = ImageDraw.Draw(img)
    for mesh in tree.findall(".//{*}mesh"):
        v = (
            np.fromstring(mesh.find("{*}source/{*}float_array").text, sep=" ").reshape(
                -1, 3
            )
            * scale
        )
        for t in mesh.findall("{*}triangles"):
            n = max(int(i.get("offset")) for i in t.findall("{*}input")) + 1
            idx = np.fromstring(t.findtext("{*}p"), sep=" ", dtype=int).reshape(-1, n)[
                :, 0
            ]
            tris = v[idx].reshape(-1, 3, 3)
            z = tris[:, :, 2]
            for tri in tris[(z.min(1) <= 1.5) & (z.max(1) > 1.5)]:
                pts = []
                for a, b in zip(tri, np.roll(tri, 1, axis=0)):
                    if min(a[2], b[2]) <= 1.5 < max(a[2], b[2]):
                        pts.append(
                            tuple(
                                ((a + (b - a) * (1.5 - a[2]) / (b[2] - a[2]))[:2] + 1)
                                * 10
                            )
                        )
                draw.line(pts, 255, width=2)
    return np.asarray(img) > 0


def rectangles(grid):
    grid = grid.copy()
    for y, row in enumerate(grid):
        for x in np.flatnonzero(row):
            if not row[x]:
                continue
            end = x + 1
            while end < len(row) and row[end]:
                end += 1
            top = y + 1
            while top < len(grid) and grid[top, x:end].all():
                top += 1
            grid[y:top, x:end] = False
            yield [[x / 10, y / 10, 0], [end / 10, top / 10, 3]]


class Office(World):
    size = np.array([60.0, 47.0, 3.0])

    def __init__(self):
        super().__init__("empty", 0)
        self.name = "office"
        self.mesh = np.concatenate([list(rectangles(raster())), self.mesh])
        self.padded = self.mesh + np.array([[-0.25], [0.25]])


def export(w, out, *, walls_only=False):
    from explab_framework.sim import triangles

    # One static mesh avoids creating a thousand separate Gazebo links.
    mesh = w.mesh[w.mesh[:, 0, 2] == 0] if walls_only else w.mesh
    tri = triangles(mesh)
    cross = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    center = mesh.mean(1).repeat(12, axis=0)
    flip = ((tri.mean(1) - center) * cross).sum(1) < 0
    tri[flip] = tri[flip, ::-1]
    cross[flip] *= -1
    records = np.zeros(
        len(tri),
        dtype=[("normal", "<f4", 3), ("points", "<f4", (3, 3)), ("attr", "<u2")],
    )
    records["normal"] = cross / np.linalg.norm(cross, axis=1)[:, None]
    records["points"] = tri
    path = out / "office.stl"
    path.write_bytes(bytes(80) + len(tri).to_bytes(4, "little") + records.tobytes())
    root = ET.fromstring(
        '<sdf version="1.9"><world name="explab"><model name="room"><static>true</static><link name="office"/></model></world></sdf>'
    )
    for tag in ("visual", "collision"):
        g = ET.SubElement(root.find(".//link"), tag, name=tag)
        ET.SubElement(
            ET.SubElement(ET.SubElement(g, "geometry"), "mesh"), "uri"
        ).text = path.resolve().as_uri()
    ET.ElementTree(root).write(out / "room.sdf")
