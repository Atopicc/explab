from xml.etree import ElementTree as ET

import numpy as np
import pytest
from explab import VelocityCommand
from explab_framework.sitl import launch_clearance, limit, observe

from algorithms.voxel_frontier import Frontier
from examples.sitl_scene import build, export
from scripts.fetch_scenes import ASSETS, CACHE


def test_camera_geometry():
    packet = [
        100000000,
        98000000,
        [1, 2, 1.5],
        [0, 0, 1, 1],
        [4, 3, -2],
        [[1, 0, 0], [1, 1, 0], [1, 0, 0]],
        [1, 2.5, -1],
    ]
    obs = observe(packet)
    np.testing.assert_allclose(obs.state.linear, [3, 4, 2])
    np.testing.assert_allclose(obs.scan.directions[0], [0, 1, 0], atol=1e-6)
    np.testing.assert_allclose(obs.scan.origins[0], [1, 2.13233, 1.76078])
    np.testing.assert_array_equal(obs.scan.valid, [True, True, False])
    np.testing.assert_array_equal(obs.scan.hit, [True, False, False])
    np.testing.assert_array_equal(obs.scan.ranges_m, [1, 3, 3])
    packet[1] = 0
    with pytest.raises(ValueError, match="stale"):
        observe(packet)


def test_limits():
    cmd = VelocityCommand(np.array([-3, 0, 2]), 3)
    np.testing.assert_allclose(limit(cmd, np.array([0.6, 2.0, 2.1])), [0, 0, 0, 1.8])
    act = limit(cmd, np.array([1.5, 2, 1.5]))
    assert np.linalg.norm(act[:3]) == pytest.approx(0.55)


@pytest.mark.parametrize(
    "name", ["cafe", "library", "depot", "two_rooms", "shelves", "empty"]
)
def test_sitl_scene(tmp_path, name):
    if name in ("cafe", "library", "depot") and not all(
        (CACHE / (k + ".sdf")).exists() for k in ASSETS if k != "office"
    ):
        pytest.skip("run scripts/fetch_scenes.py")
    w = build(name, 0)
    cells = (np.array(list(launch_clearance(Frontier()).free)) + 0.5) / 4
    for lo, hi in w.mesh:
        assert not np.any(np.all((cells >= lo) & (cells <= hi), axis=1))
    path = tmp_path / "room.sdf"
    export(w, path)
    links = ET.parse(path).findall("world/model/link")
    assert len(links) == len(w.mesh)
    for link, (lo, hi) in zip(links, w.mesh):
        np.testing.assert_allclose(
            np.fromstring(link.findtext("pose"), sep=" ")[:3], (lo + hi) / 2
        )
        for kind in ["collision", "visual"]:
            np.testing.assert_allclose(
                np.fromstring(link.findtext(kind + "/geometry/box/size"), sep=" "),
                hi - lo,
            )
