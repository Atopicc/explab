import numpy as np
from explab_framework.metrics import Evaluator, traverse
from explab_framework.sim import Sim, World


def test_visibility():
    s = Sim(World("two_rooms", 42), [1, 1, 1])
    e = Evaluator(s)
    assert e.update(s.scan(dropout=1)) == 0
    f = e.update(s.scan())
    assert 0 < f < 1 and e.update(s.scan()) == f
    assert (14, 4, 4) not in e.seen
    assert traverse(np.array([[0.1] * 3]), np.array([[1.0] * 3]), np.array([0.4])) == {
        (0, 0, 0),
        (1, 1, 1),
    }
