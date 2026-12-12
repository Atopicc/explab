import numpy as np
from explab.frames import ENU_NED, FLU_FRD, convert_attitude
from explab_framework.sim import World

from examples.export_sdf import scene


def test_sdf():
    w = World("two_rooms", 42)
    links = scene(w.mesh).findall(".//link")
    assert len(links) == len(w.mesh)
    for link, (lo, hi) in zip(links, w.mesh):
        np.testing.assert_allclose(
            np.fromstring(link.findtext("pose"), sep=" ")[:3], (lo + hi) / 2
        )
        for part in ["collision", "visual"]:
            np.testing.assert_allclose(
                np.fromstring(link.findtext(part + "/geometry/box/size"), sep=" "),
                hi - lo,
            )


def test_frames():
    assert np.array_equal(ENU_NED @ [1, 2, 3], [2, 1, -3])
    assert np.array_equal(FLU_FRD @ [1, 2, 3], [1, -2, -3])
    q = np.array([0, 0, 1, 1]) / np.sqrt(2)
    np.testing.assert_allclose(convert_attitude(q), [0, 0, 0, 1], atol=1e-8)
    np.testing.assert_allclose(convert_attitude(convert_attitude(q)), q, atol=1e-8)


def test_pcd_matches_boxes():
    from examples.paper_scene import surface

    xyz = surface(np.array([[[0, 0, 0], [1, 1, 1]]]), 0.5)
    assert len(xyz) == 26 and np.all(((xyz == 0) | (xyz == 1)).any(axis=1))
