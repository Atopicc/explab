import pytest


@pytest.mark.rl
def test_env():
    pytest.importorskip("stable_baselines3")
    from gymnasium.utils.env_checker import check_env

    from examples.learning import Task

    a, b = Task(), Task()
    check_env(a, skip_render_check=True)
    b.reset(seed=1)
    b.step(18)
    a.reset(seed=1)
    assert b.sim.tick == 1 and len(b.graph.history) == 2
