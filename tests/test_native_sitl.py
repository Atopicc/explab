import numpy as np
import pytest

from examples.native_sitl import follow
from examples.office import OFFSET, START, Office, export, raster, rectangles
from scripts.fetch_scenes import CACHE


def test_grid_partition():
    g = np.random.default_rng(1).random((80, 60)) < 0.36
    count = np.zeros(g.shape, int)
    for a, b in rectangles(g):
        x, y = np.rint(np.array(a[:2]) * 10).astype(int)
        u, v = np.rint(np.array(b[:2]) * 10).astype(int)
        count[y:v, x:u] += 1
    np.testing.assert_array_equal(count, g)


def test_native_follower():
    assert not follow(None, START, 0, False).any()
    target = [*(START - OFFSET + [0, 2, 1]), -0.5]
    ground = follow(target, START, 0, True)
    assert ground[2] == 0 and ground[1] > 0.5 and ground[3] > 0
    air = follow(target, START, 0, False)
    assert air[1] > 0 and air[2] > 0 and air[3] < 0
    assert np.linalg.norm(air[:3]) <= 0.550001


@pytest.mark.skipif(
    not (CACHE / "office.dae").exists(), reason="office mesh not downloaded"
)
def test_office(tmp_path):
    w = Office()
    assert len(w.mesh) > 1000
    assert not w.blocked(START, START)
    area = np.prod((w.mesh[:-6, 1] - w.mesh[:-6, 0])[:, :2], axis=1).sum()
    assert area == pytest.approx(raster().sum() * 0.01)
    export(w, tmp_path)
    assert (tmp_path / "office.stl").stat().st_size == 84 + 50 * 12 * len(w.mesh)


def test_depth_brake():
    from types import SimpleNamespace as NS

    from examples.native_sitl import DepthBrake

    obs = NS(
        scan=NS(points=lambda: np.array([[0.5, 0.0, 0.0]])),
        state=NS(pose=NS(position_m=np.zeros(3))),
    )
    brake = DepthBrake()
    np.testing.assert_allclose(
        brake.apply(obs, np.array([0.5, 0.1, 0.0, 1.5])), [0.0, 0.1, 0.0, 1.2]
    )
    np.testing.assert_allclose(
        brake.apply(obs, np.array([-0.5, 0.0, 0.0, 0.0])), [-0.35, 0.0, 0.0, 0.0]
    )
