import json

import pytest

from algorithms.cloud_greedy import Cloud
from examples.replay import verify
from examples.report import episode


def test_recording(tmp_path):
    d = tmp_path / "run"
    result = episode(Cloud(), "Cloud", "empty", 1, 12, d)
    assert result["agent_p95_ms"] >= result["agent_p50_ms"]
    assert verify(d, Cloud()) == 12
    assert json.loads((d / "manifest.json").read_text())["target_voxels"] > 0
    with pytest.raises(FileExistsError):
        episode(Cloud(), "Cloud", "empty", 1, 12, d)
