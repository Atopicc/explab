"""Closed-loop Gazebo depth plus EXPLAB kinematics, without a flight controller."""

import argparse
import json
import os
import select
import signal
import subprocess
from pathlib import Path

import numpy as np
from explab import Observation, Pose, RangeScan, RobotState
from explab_framework.sim import beams

from scripts.probe_ros import process

from .report import episode


class Camera:
    def __init__(self, child):
        self.child = child
        self.times = []

    def __call__(self, s):
        print(json.dumps([s.p.tolist(), s.yaw]), file=self.child.stdin, flush=True)
        if not select.select([self.child.stdout], [], [], 35)[0]:
            raise TimeoutError("camera")
        line = self.child.stdout.readline()
        if not line:
            raise RuntimeError("Gazebo camera exited, check camera.log")
        stamp, r = json.loads(line)
        if self.times and stamp <= self.times[-1]:
            raise ValueError("stale depth")
        self.times.append(stamp)
        r = np.array(r, dtype="f")
        valid = r > 0
        d = beams(s.yaw)
        scan = RangeScan(
            np.broadcast_to(s.p.astype("f"), d.shape),
            d,
            np.where(valid, np.minimum(r, 3), 3),
            valid & (r <= 3),
            valid,
            stamp,
            3.0,
        )
        pose = Pose(
            s.p.copy(), np.array([0, 0, np.sin(s.yaw / 2), np.cos(s.yaw / 2)]), stamp
        )
        return Observation(RobotState(pose, s.v.copy()), scan)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("manifest", type=Path)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--steps", type=int, default=60)
    p.add_argument("--checkpoint", type=Path)
    a = p.parse_args()
    from xml.etree import ElementTree as ET

    from explab_framework.sim import World

    from .probe_scene import fixture

    m = json.loads(a.manifest.read_text())
    if not np.array_equal(World(m["world"], m["seed"]).mesh, m["boxes"]) or m[
        "start"
    ] != [1, 2, 1.5]:
        raise ValueError("manifest mismatch")
    if a.checkpoint:
        from .eval_graph import PPO, Controller

        schema = json.loads(a.checkpoint.with_name("schema.json").read_text())
        if (
            schema["shape"] != [18, 8]
            or schema["actions"] != 19
            or schema["schema"] not in (1, 2)
        ):
            raise ValueError("incompatible policy")
        agent = Controller(
            "policy",
            PPO.load(a.checkpoint, device="cpu"),
            m["seed"],
            schema.get("macro", 1),
        )
        name = "Graph"
    else:
        from algorithms.cloud_greedy import Cloud

        agent = Cloud()
        name = "Cloud"
    a.out.mkdir(parents=True)
    sdf = a.out / "camera.sdf"
    ET.ElementTree(fixture(m)).write(sdf)
    os.environ.update(GZ_PARTITION=f"explab_loop_{os.getpid()}", GZ_IP="127.0.0.1")
    prefix = [".deps/bin/micromamba", "run", "-p", str(Path(".deps/jazzy").resolve())]
    with (
        process(
            prefix
            + ["gz", "sim", "-s", "-r", "--headless-rendering", str(sdf.resolve())],
            a.out / "server.log",
        ),
        (a.out / "camera.log").open("x") as log,
    ):
        c = subprocess.Popen(
            prefix + ["python", "scripts/gz_camera.py"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=log,
            text=True,
            start_new_session=True,
        )
        sensor = Camera(c)
        try:
            episode(
                agent, name, m["world"], m["seed"], a.steps, a.out / "episode", sensor
            )
        finally:
            (a.out / "timestamps.json").write_text(json.dumps(sensor.times))
            c.stdin.close()
            try:
                c.wait(4)
            except subprocess.TimeoutExpired:
                os.killpg(c.pid, signal.SIGKILL)
                c.wait()


if __name__ == "__main__":
    main()
