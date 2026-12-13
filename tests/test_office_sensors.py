import numpy as np
import pytest

from scripts.office_sensors import DisplayCloud, hits, settings


def test_filter_preserves_wrapped_pairs_and_rejects_spikes():
    r = np.array([[3.01, np.inf, 1.0, np.nan, 22, 22, 3.0]])
    assert hits(r, 12).tolist() == [[True, False, False, False, False, False, True]]


def test_clear_only_traversed_voxels():
    m = DisplayCloud()
    origin = np.array([0.0, 0.0, 1.0])
    m.update(origin, np.array([[1.0, 0.0, 1.0], [0.0, 1.0, 1.0]]))
    m.update(origin, np.array([[2.0, 0.0, 1.0]]))
    assert m.cells == {(16, 0, 8), (0, 8, 8)}
    m.update(origin, np.empty((0, 3)))
    assert len(m.cells) == 2


def test_setting_validation():
    data = {"budget": 0.3}
    settings(data, {"budget": 0.1})
    assert data["budget"] == 0.1
    for bad in [
        {"typo": 1.0},
        {"budget": float("nan")},
        {"budget": 1},
        {"budget": -0.1},
    ]:
        with pytest.raises(ValueError):
            settings(data, bad)
