import numpy as np
import pytest
from explab_framework.metrics import Evaluator, traverse
from explab_framework.sim import Sim, World, raycast, triangles


def test_triangle_rays():
    w = World("shelves", 1)
    mesh = triangles(w.mesh)
    d = np.random.default_rng(7).normal(size=(500, 3))
    o = np.broadcast_to([1.0, 2.0, 1.5], d.shape)
    a = raycast(mesh, o, d, 3.0)
    b = raycast(w.mesh, o, d, 3.0)
    np.testing.assert_allclose(a[0], b[0], atol=1e-5)
    np.testing.assert_array_equal(a[1], b[1])
    t = np.array([[[1.0, -1, -1], [1, 1, -1], [1, 0, 1]]])
    _r, h, v = raycast(t, [[0, 0, 0]] * 3, [[2, 0, 0], [0, 1, 0], [0, 0, 0]], 1)
    assert h.tolist() == [True, False, False] and v.tolist() == [True, True, False]


def test_extrinsics():
    sim = Sim(World("empty", 4))
    rot = np.array([[0.0, -1, 0], [1, 0, 0], [0, 0, 1]])
    s = sim.scan(rotation=rot, offset=[0.1, 0, 0])
    np.testing.assert_allclose(s.origins[0], [1.1, 2, 1.5])
    np.testing.assert_allclose(s.directions[76], [0, 1, 0], atol=1e-6)
    assert s.ranges_m[76] == 2
    with pytest.raises(ValueError):
        sim.scan(rotation=-np.eye(3))
    with pytest.raises(ValueError):
        sim.scan(offset=[-2, 0, 0])
    with pytest.raises(ValueError):
        sim.scan(dropout=1.1)
    assert np.allclose(np.linalg.norm(sim.scan(mode="lidar").directions, axis=1), 1)


def test_invalid_and_noise():
    sim = Sim(World("empty", 42))
    ev = Evaluator(sim)
    s = sim.scan(noise=0.5)
    ref = Sim(World("empty", 42)).scan(noise=0.5)
    np.testing.assert_array_equal(s.ranges_m, ref.ranges_m)
    s.directions[:] = np.nan
    assert ev.update(s) == 0
    assert traverse(
        np.array([[0.5, 0.5, 0.5]]), np.array([[-1.0, 0, 0]]), np.array([0.5])
    ) == {(1, 2, 2), (0, 2, 2)}
