"""Live checks require the local simulator. Explicit -m sitl runs a fresh test."""

import json
import os
import subprocess
from pathlib import Path

import pytest


@pytest.mark.sitl
def test_sitl_telemetry(tmp_path):
    out = tmp_path / "sitl"
    if not Path(".deps/messages/share/px4_msgs/local_setup.bash").exists():
        pytest.skip("SITL packages absent")
    run = subprocess.run(["scripts/check_sitl.sh", str(out)], timeout=160, check=False)
    if run.returncode == 77:
        pytest.skip("missing simulation dependencies")
    assert run.returncode == 0
    m = json.loads((out / "summary.json").read_text())
    assert m["arming_state"] == 1 and m["pose_frame"] == 1
    for t in [
        "/clock",
        "/fmu/out/vehicle_odometry",
        "/fmu/out/vehicle_status_v4",
        "/depth_camera",
        "/camera_info",
    ]:
        assert m[t]["seconds"] >= 30 and m[t]["nonmonotonic"] == 0
    assert (out / "bag/metadata.yaml").exists()


@pytest.mark.ros
def test_ros_camera(tmp_path):
    if not Path(".deps/jazzy/bin/gz").exists():
        pytest.skip("Gazebo absent")
    from xml.etree import ElementTree as ET

    from explab_framework.sim import World

    from examples.probe_scene import fixture

    sdf = tmp_path / "probe.sdf"
    ET.ElementTree(
        fixture({"boxes": World("two_rooms", 42).mesh, "start": [1, 2, 1.5]})
    ).write(sdf)
    command = [
        ".deps/bin/micromamba",
        "run",
        "-p",
        str(Path(".deps/jazzy").resolve()),
        "python",
        "scripts/probe_ros.py",
        str(sdf),
        str(tmp_path / "out"),
        "--seconds",
        "4",
    ]
    env = dict(
        os.environ,
        LD_LIBRARY_PATH=str(Path(".deps/bridge-libs/lib").resolve())
        + ":"
        + os.environ.get("LD_LIBRARY_PATH", ""),
    )
    subprocess.run(command, env=env, timeout=55, check=True)
    assert json.loads((tmp_path / "out/summary.json").read_text())["samples"] >= 30
