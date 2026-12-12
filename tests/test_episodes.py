import numpy as np
import pytest
from explab_framework.metrics import Evaluator
from explab_framework.sim import Sim, World

from algorithms.cloud_greedy import Cloud


def rollout(factory, w):
    sim = Sim(w)
    ev = Evaluator(sim)
    start = ev.update(sim.scan())
    controller = factory()
    path = []
    for _ in range(60):
        cmd = controller(sim.observe())
        sim.step(cmd.linear_enu_mps, cmd.yaw_rate_radps)
        assert not sim.collision
        path.append(sim.p)
        ev.update(sim.scan())
    assert sim.distance > 0 and ev.update(sim.scan()) > start
    return path


@pytest.mark.parametrize("algorithm", ["cloud", "frontier"])
def test_deterministic(algorithm):
    if algorithm == "cloud":
        factory = Cloud
    else:
        from algorithms.voxel_frontier import Frontier

        factory = Frontier
    for name in ("empty", "two_rooms"):
        w = World(name, 42)
        np.testing.assert_allclose(rollout(factory, w), rollout(factory, w))


def test_unseen():
    a = World("two_rooms", 42)
    b = World("two_rooms", 42)
    b.mesh = np.vstack([b.mesh, [[[5, 1, 0], [5.1, 2, 3]]]])
    x, y = Sim(a).observe(), Sim(b).observe()
    np.testing.assert_array_equal(x.scan.ranges_m, y.scan.ranges_m)
    np.testing.assert_array_equal(Cloud()(x).linear_enu_mps, Cloud()(y).linear_enu_mps)
