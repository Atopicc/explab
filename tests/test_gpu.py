import numpy as np
import pytest


@pytest.mark.gpu
def test_batch():
    wp = pytest.importorskip("warp")
    if not wp.is_cuda_available():
        pytest.skip("CUDA device inaccessible")
    from explab_framework.gpu import Batch
    from explab_framework.sim import Sim, World

    w = World("two_rooms", 42)
    batch = Batch(w, 32)
    s = Sim(w)
    first = Sim(w)
    first.step([0.8, 0.25, 0.08], 0)
    initial = first.p
    for t in range(200):
        if t % 25 == 0:
            s = Sim(w)
        reset = np.full(32, t % 25 == 0)
        reset[1] = True
        v = np.tile([0.8, 0.25, 0.08], (32, 1))
        s.step(v[0], 0)
        p, h, r, c = batch.step(v, reset)
        assert np.allclose(p[0], s.p, atol=1e-4)
        assert np.allclose(p[1], p[0] if not t % 25 else initial)
        assert bool(c[0]) == s.collision
        scan = s.scan()
        assert np.array_equal(h[0], scan.hit)
        assert np.allclose(r[0], scan.ranges_m, atol=1e-3)
        if s.collision:
            s = Sim(w)
            batch = Batch(w, 32)


@pytest.mark.gpu
def test_gpu_collision_and_independent_recovery():
    wp = pytest.importorskip("warp")
    if not wp.is_cuda_available():
        pytest.skip("CUDA inaccessible")
    from explab_framework.gpu import Batch
    from explab_framework.sim import Sim, World

    w = World("two_rooms", 0)
    batch = Batch(w, 2)
    sim = Sim(w)
    for _ in range(20):
        sim.step([0, 1, 0], 0)
        p, _, _, c = batch.step([[0, 1, 0], [0, 0, 0]], [False, False])
        assert bool(c[0]) == sim.collision and not c[1]
        np.testing.assert_allclose(p[0], sim.p, atol=1e-4)
        if sim.collision:
            break
    assert sim.collision
    p, _, _, c = batch.step(np.zeros((2, 3)), [True, False])
    np.testing.assert_allclose(p, [[1, 2, 1.5], [1, 2, 1.5]])
    assert not c.any()
    with pytest.raises(ValueError):
        batch.step(np.full((2, 3), np.nan), [True, True])
