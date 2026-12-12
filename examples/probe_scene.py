"""Generate a fixed camera fixture for validating Gazebo intrinsics and depth."""

import argparse
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

from .export_sdf import scene


def fixture(manifest):
    root = scene(np.asarray(manifest["boxes"]))
    w = root.find("world")
    for name, cls in [
        ("user-commands", "UserCommands"),
        ("physics", "Physics"),
        ("sensors", "Sensors"),
        ("scene-broadcaster", "SceneBroadcaster"),
    ]:
        plugin = ET.SubElement(
            w,
            "plugin",
            filename=f"gz-sim-{name}-system",
            name=f"gz::sim::systems::{cls}",
        )
        if name == "sensors":
            ET.SubElement(plugin, "render_engine").text = "ogre2"
    rig = ET.SubElement(w, "model", name="calibration")
    ET.SubElement(rig, "static").text = "true"
    ET.SubElement(rig, "pose").text = " ".join(map(str, manifest["start"])) + " 0 0 0"
    link = ET.SubElement(rig, "link", name="base")
    link.append(
        ET.fromstring("""<sensor name="depth" type="depth_camera">
    <always_on>true</always_on><update_rate>10</update_rate>
    <topic>/explab/depth</topic>
    <camera><horizontal_fov>1.888</horizontal_fov>
    <image><width>320</width><height>240</height></image>
    <clip><near>0.05</near><far>8</far></clip>
    <camera_info_topic>/explab/camera_info</camera_info_topic></camera>
    </sensor>""")
    )
    ET.indent(root)
    return root


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("manifest", type=Path)
    parser.add_argument("out", type=Path)
    a = parser.parse_args()
    with a.out.open("xb") as f:
        ET.ElementTree(fixture(json.loads(a.manifest.read_text()))).write(f)
