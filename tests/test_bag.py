from types import SimpleNamespace

import numpy as np
import pytest
from explab_framework.recording import depth_image, project, read_tracks


def test_depth():
    image = SimpleNamespace(
        width=2,
        height=1,
        encoding="16UC1",
        step=6,
        is_bigendian=True,
        data=np.array([3, 232, 0, 0, 9, 9], dtype="u1"),
    )
    depth = depth_image(image)
    assert depth[0, 0] == 1 and np.isnan(depth[0, 1])
    scan = project(depth, [1, 0, 0, 0, 1, 0, 0, 0, 1], [1, 2, 3], [0, 0, 0, 1], 5)
    assert scan.valid.tolist() == [True, False]
    np.testing.assert_allclose(scan.points(), [[2, 2, 3]])
    image.encoding = "mono8"
    with pytest.raises(ValueError):
        depth_image(image)


def test_rosbag(tmp_path):
    pytest.importorskip("rosbags")
    from rosbags.rosbag2 import Writer
    from rosbags.typesys import Stores, get_typestore

    store = get_typestore(Stores.ROS2_JAZZY)
    t = store.types
    name = "geometry_msgs/msg/PoseStamped"
    with Writer(tmp_path / "poses", version=9) as w:
        conn = w.add_connection("/pose", name, typestore=store)
        for i in range(3):
            header = t["std_msgs/msg/Header"](
                t["builtin_interfaces/msg/Time"](i, 0), "world"
            )
            p = t["geometry_msgs/msg/Point"](float(i), 0.0, 1.0)
            q = t["geometry_msgs/msg/Quaternion"](0.0, 0.0, 0.0, 1.0)
            msg = t[name](header, t["geometry_msgs/msg/Pose"](p, q))
            w.write(conn, i * 10**9, store.serialize_cdr(msg, name))
    rows, info = read_tracks(tmp_path / "poses", "/pose")
    assert len(rows) == 3 and info["distance_m"] == 2 and info["coverage"] is None
