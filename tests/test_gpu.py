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
