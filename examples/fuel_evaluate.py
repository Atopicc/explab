"""Offline EXPLAB coverage on the shared FUEL scene with timestamp-interpolated poses."""

import argparse
import itertools
import json
from pathlib import Path

import numpy as np
from explab_framework.metrics import Evaluator
from explab_framework.recording import depth_image, project, read_tracks, stamp_ns
from explab_framework.sim import Sim, World
from rosbags.highlevel import AnyReader
from scipy.spatial.transform import Rotation, Slerp

from .report import save_csv


def evaluate(bag, manifest, paper="FUEL"):
    m = json.loads(manifest.read_text())
    w = World(m["world"], m["seed"])
    if not np.array_equal(w.mesh, m["boxes"]):
        raise ValueError("wrong scene")
    ev = Evaluator(Sim(w, m["start"]))
    poses, info = read_tracks(bag, "/state_ukf/odom")
    start = poses[0][0]
    t = np.array([p[0] - start for p in poses])
    xyz = np.array([p[1:4] for p in poses])
    orientation = Slerp(t, Rotation.from_quat([p[4:] for p in poses]))
    records = []
    ignored = 0
    with AnyReader([bag]) as reader:
        for c, _, raw in reader.messages(
            connections=[
                c for c in reader.connections if c.topic == "/pcl_render_node/depth"
            ]
        ):
            msg = reader.deserialize(raw, c.msgtype)
            stamp = stamp_ns(msg)
            dt = stamp - start
            j = t.searchsorted(dt)
            if not 0 < j < len(t) or t[j] - t[j - 1] > 100000000:
                ignored += 1
                continue
            p = xyz[j - 1] + (xyz[j] - xyz[j - 1]) * (dt - t[j - 1]) / (t[j] - t[j - 1])
            q = orientation(dt).as_quat()
            if (msg.width, msg.height) != (640, 480):
                raise ValueError("unexpected calibration")
            scan = project(
                depth_image(msg),
                [387.229, 0, 321.046, 0, 387.229, 243.449, 0, 0, 1],
                p,
                q,
                stamp,
                limit=5.0,
                stride=16,
            )
            f = ev.update(scan)
            records.append(
                {
                    "time_s": dt * 1e-9,
                    "reachable_free_coverage": f,
                    "valid": int(scan.valid.sum()),
                }
            )
    if not records:
        raise ValueError("no synchronized observations")
    info.update(
        coverage=records[-1]["reachable_free_coverage"],
        metric="reachable_free_coverage",
        initial=records[0]["reachable_free_coverage"],
        target_voxels=len(ev.target),
        frames=len(records),
        unpaired=ignored,
        depth_stride=16,
        source=f"{paper} simulated depth, odometry interpolation up to 100 ms bracket, first-hit clipped",
        mode=f"offline scoring of recorded {paper} closed loop",
        conservative_segment_flags=sum(
            w.blocked(a, b) for a, b in itertools.pairwise(xyz)
        ),
    )
    return info, records


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("bag", type=Path)
    p.add_argument("manifest", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--paper", choices=["FUEL", "FAEP"], default="FUEL")
    a = p.parse_args()
    info, records = evaluate(a.bag, a.manifest, a.paper)
    a.out.mkdir(parents=True)
    (a.out / "summary.json").write_text(json.dumps(info, indent=2))
    save_csv(a.out / "coverage.csv", records)
    print(info)
