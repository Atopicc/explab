import json

import networkx as nx
import numpy as np
import pytest
from explab_framework.research import camera, depth, ground_step, lidar, rooms
from explab_framework.sim import World

from algorithms.voxel_frontier import NearestFrontier, UtilityFrontier
from examples.research_score import score


def test_sensor_geometry():
    w = rooms(0)
    np.testing.assert_array_equal(w.size, [24, 16, 3])
    np.testing.assert_array_equal(World.size, [6, 4, 3])
    rot = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    image = depth(w.mesh, [10.0, 2.0, 1.5], rot, camera())
    assert image.shape == (120, 160)
    assert image[60, 80] == 1800 and image[61, 83] == 1800
    np.testing.assert_allclose(np.linalg.norm(lidar(), axis=1), 1)


def test_ground_feedback():
    w = rooms(1)
    p = np.array([11.5, 1.0, 1.5])
    q, blocked = ground_step(w, p, [15, 1, 0], 0.1)
    assert blocked and np.array_equal(q, p)
    q, blocked = ground_step(w, p, [10, 1, 0], 0.1)
    assert not blocked
    np.testing.assert_allclose(q, [11.4, 1.0, 1.5])


def test_rankings():
    g = nx.path_graph([(i, 0, 0) for i in range(11)])
    frontier = np.zeros((14, 4, 4), bool)
    frontier[10] = True
    options = {(0, 0, 0), (4, 0, 0), (10, 0, 0)}
    params = (g, (0, 0, 0), options, frontier, np.zeros(3))
    agent = NearestFrontier()
    assert agent.select(*params) == (4, 0, 0)
    assert agent.select(*params) == (10, 0, 0)
    assert agent.select(*params) is None
    assert UtilityFrontier().select(*params) == (10, 0, 0)


def test_score(tmp_path):
    m = {"agent": "TARE", "scale": [4, 4, 1], "world": "two_rooms", "seed": 0}
    (tmp_path / "manifest.json").write_text(json.dumps(m))
    rows = np.array([[t, 4 + t, 8, 1.5, *np.eye(3).flatten()] for t in [0, 1]])
    np.savez(tmp_path / "trace.npz", poses=rows, actions=[[0, 5, 8, 1.5]])
    r = score(tmp_path)
    assert r["distance_m"] == 1 and r["flagged_segments"] == 0
    assert 0 < r["initial"] <= r["sparse_reachable_fraction"] <= 1
    np.savez(tmp_path / "trace.npz", poses=rows[::-1], actions=[[0, 5, 8, 1.5]])
    with pytest.raises(ValueError):
        score(tmp_path)


def test_threshold_censoring():
    from examples.frontier_metrics import measure

    rows = [
        {"sim_s": i, "distance": i / 2, "reachable_free_coverage": f}
        for i, f in enumerate([0.4, 0.8, 0.9])
    ]
    result = measure(rows)
    assert result["time_80_s"] == 1
    assert result["distance_90_m"] == 1
    assert result["time_95_s"] is None
    assert result["mean_observed_fraction"] == pytest.approx(0.725)
    with pytest.raises(ValueError):
        measure(rows[::-1])


def test_next_view_replay():
    from explab_framework.sim import Sim

    from algorithms.next_view import NextView

    sim = Sim(World("two_rooms", 0))
    a, b = NextView(), NextView()
    for _ in range(40):
        obs = sim.observe()
        u, v = a(obs), b(obs)
        np.testing.assert_array_equal(u.linear_enu_mps, v.linear_enu_mps)
        assert u.yaw_rate_radps == v.yaw_rate_radps
        sim.step(u.linear_enu_mps, u.yaw_rate_radps)
    assert np.linalg.norm(sim.p - [1, 2, 1.5]) > 0.1
