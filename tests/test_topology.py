"""Offline checks for graph RL data boundaries and pinned source preparation."""

import subprocess

import pytest

from scripts import topology_sources


@pytest.mark.rl
@pytest.mark.parametrize("width", [15, 27, 40])
def test_graph_batch(width):
    pytest.importorskip("torch")
    from algorithms.topology_sac import unpack

    obs, future, state, following, action, reward, done = unpack(tuple(range(width)))
    if width == 40:
        assert obs == (*range(8), 38)
        assert future == (*range(11, 19), 39)
        assert state == (*range(19, 27), 38, 35, 36)
        assert following == (*range(27, 35), 39, 36, 37)
        assert (action, reward, done) == (8, 9, 10)
    else:
        assert obs == tuple(range(6))
        assert future == tuple(range(9, 15))
        assert state == (obs if width == 15 else tuple(range(15, 21)))
        assert following == (future if width == 15 else tuple(range(21, 27)))
        assert (action, reward, done) == (6, 7, 8)


def test_stage_uses_pinned_code_and_detects_extra_maps(tmp_path, monkeypatch):
    repo = tmp_path / "ARiADNE"
    repo.mkdir()

    def git(*args):
        return subprocess.check_output(
            ["git", "-C", str(repo), *args], text=True
        ).strip()

    git("init", "-q")
    (repo / "maps").mkdir()
    (repo / "maps" / "a.png").touch()
    (repo / "env.py").write_text("os.listdir(map_dir)")
    (repo / "sensor.py").write_text("robot_belief.itemset((y, x), k)")
    (repo / "utils.py").write_text("np.lib.pad")
    git("add", ".")
    monkeypatch.setattr(topology_sources, "source", lambda method: repo)
    monkeypatch.setitem(
        topology_sources.SOURCES, "ariadne", ("ARiADNE", git("write-tree"))
    )
    (repo / "utils.py").write_text("uncommitted edit")
    staged, maps = topology_sources.stage("ariadne", tmp_path)
    assert (staged / "utils.py").read_text() == "np.pad"
    assert (repo / "utils.py").read_text() == "uncommitted edit"
    assert maps == ["a.png"]
    (repo / "maps" / "extra.png").touch()
    with pytest.raises(RuntimeError, match="Unexpected maps"):
        topology_sources.stage("ariadne", repo)
