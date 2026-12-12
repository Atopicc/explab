import numpy as np
import pytest
from explab_framework.sim import Sim, World, beams, raycast


def test_geometry():
    w = World("two_rooms", 42)
    lengths, hits, valid = raycast(
        w.mesh, [[1, 1, 1]] * 4, [[1, 0, 0], [0, 0, -1], [0, 1, 0], [np.nan, 1, 0]], 4
    )
    np.testing.assert_allclose(lengths[:3], [1.95, 1, 3], atol=1e-4)
    assert hits.tolist() == valid.tolist() == [True, True, True, False]
    assert w.blocked([1, 1, 1], [5, 1, 1])
    assert not w.blocked([1, 2, 1], [5, 2, 1])
    with pytest.raises(ValueError):
        Sim(w, start=[3, 1, 1])
    assert np.allclose(beams(np.pi / 2)[len(beams(0)) // 2], [0, 1, 0])
    s = Sim(w)
    assert not s.scan(dropout=1).valid.any()
    assert not s.scan(limit=0.1).hit.any()
    s.step([10, 0, 0], 0)
    assert np.linalg.norm(s.v) <= 0.4
