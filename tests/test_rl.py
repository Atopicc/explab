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


@pytest.mark.rl
def test_macro_and_autoreset():
    pytest.importorskip("stable_baselines3")
    import numpy as np
    from stable_baselines3.common.vec_env import DummyVecEnv

    from examples.learning import Task

    v = DummyVecEnv([lambda: Task(macro=2) for _ in range(8)])
    v.seed(44)
    start = v.reset()
    assert len({e.seed_id for e in v.envs}) == 8
    v.envs[0].sim.tick = 299
    _x, r, done, infos = v.step(np.full(8, 18))
    assert done.tolist() == [True] + [False] * 7
    assert infos[0]["TimeLimit.truncated"] and "terminal_observation" in infos[0]
    assert v.envs[0].sim.tick == 0 and v.envs[1].sim.tick == 2
    assert len(v.envs[1].graph.history) == 3 and np.isfinite(r).all()
    v.seed(44)
    np.testing.assert_array_equal(v.reset(), start)
    v.close()


@pytest.mark.rl
def test_masked():
    pytest.importorskip("stable_baselines3")
    import torch
    from stable_baselines3 import PPO

    from examples.learning import MaskedPolicy, Pool, Task

    model = PPO(
        MaskedPolicy,
        Task(),
        n_steps=8,
        batch_size=8,
        policy_kwargs={"features_extractor_class": Pool, "net_arch": [32]},
    )
    x = torch.zeros((4, 18, 8))
    x[1:, 4, 7] = 1
    p = model.policy.get_distribution(x).distribution.probs
    assert p[0, 18] == 1 and (p[:, :4] == 0).all() and (p[1:, 4] > 0).all()
    actions, _, lp = model.policy(x)
    _, lp2, _ = model.policy.evaluate_actions(x, actions)
    torch.testing.assert_close(lp, lp2)
