import base64

import numpy as np

from examples.office_mission import Mission, beams, reachable


def test_reachable():
    walls = np.zeros((30, 50), bool)
    walls[:, 25] = True
    walls[10:14, 25] = False
    mask = reachable(walls, [1, 1])
    assert mask[10, 10] and not mask[10, 40]
    assert not mask[1, 1] and not mask[:, 25].any()
    walls[10:18, 25] = False
    assert reachable(walls, [1, 1])[10, 40]


def test_depth_projection():
    img = np.ones((120, 160), "<f4")
    packet = [0, 0, [0, 0, 0], [0, 0, 0, 1], None, None, None, base64.b64encode(img)]
    origin, dirs, d = beams(packet)
    np.testing.assert_allclose(origin, [0.13233, 0])
    np.testing.assert_allclose((dirs * d[:, None])[:, 0], 1)


def test_finish_can_be_transient(tmp_path, monkeypatch):
    class Dummy:
        total = 100

        def update(self, p):
            return 10

    monkeypatch.setattr("examples.office_mission.Coverage", Dummy)
    path = tmp_path / "launch.log"
    path.write_text("from EXEC_TRAJ to FINISH\n")
    mission = Mission(tmp_path)

    def tick(s):
        return mission.update([s * 1e9, None, [0, 0, 0]], 0)[1]

    with mission.log, path.open("a") as f:
        assert tick(0) is None
        print("from FINISH to PLAN_TRAJ", file=f, flush=True)
        assert tick(10) is None
        print("Exploration completed, returning home", file=f, flush=True)
        assert tick(20) is None
        assert tick(28) == "planner_finish"


def test_camera_rescan():
    from examples.native_sitl import Rescan

    scan = Rescan()
    act = np.array([0.2, 0, 0.05, 0])
    for i in range(55):
        result = scan.apply([i * 200000000, None, [1, 1, 1]], act)
    np.testing.assert_allclose(result, [0, 0, 0.05, 1.1])
    np.testing.assert_allclose(scan.apply([18000000000, None, [1, 1, 1]], act), act)


def test_sideways_motion_and_velocity_reference(monkeypatch):
    from examples import office_mission
    from examples.native_sitl import follow, wall_guard
    from examples.office import OFFSET, START

    angles = np.linspace(-0.6, 0.6, 101)
    rays = np.column_stack((np.cos(angles), np.sin(angles)))
    monkeypatch.setattr(
        office_mission, "beams", lambda _: (START[:2], rays, 0.55 / rays[:, 0])
    )
    cmd = follow([*(START - OFFSET), 0, 0.2, 0.25, 0], START, 0, False)
    np.testing.assert_allclose(cmd, [0.2, 0.25, 0, 0])
    np.testing.assert_allclose(
        wall_guard([0, None, START], cmd, True), [0, 0.25, 0, 0], atol=1e-7
    )


def test_guard_lidar_excluded_from_depth_score():
    img = np.full((120, 160), 2.0, dtype="<f4")
    packet = [0, 0, [1, 2, 3], [0, 0, 0, 1], None, None, None, base64.b64encode(img)]
    for before, after in zip(
        beams(packet), beams(packet + [["unused guard scan"]]), strict=True
    ):
        np.testing.assert_allclose(before, after)


def test_mission_report_requires_successful_capture(tmp_path):
    import pytest

    from examples.mission_report import measure

    (tmp_path / "manifest.json").write_text('{"agent":"EPIC","mission":true}')
    (tmp_path / "mission.json").write_text('{"agent":"EPIC","stop":"stationary"}')
    with pytest.raises(ValueError, match="incomplete"):
        measure(tmp_path, None)


def test_mission_report_rejects_duplicate_agents(tmp_path):
    import pytest

    from examples.mission_report import report

    (tmp_path / "manifest.json").write_text('{"agent":"TARE"}')
    with pytest.raises(ValueError, match="each"):
        report(tmp_path, [tmp_path] * 5)
