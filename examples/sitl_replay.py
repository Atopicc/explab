"""Validate recorded SITL messages offline without connecting to ROS."""

import argparse
import json
from pathlib import Path

import numpy as np
from explab.frames import ENU_NED, convert_attitude
from explab_framework.recording import depth_image, stamp_ns
from rosbags.typesys import Stores, get_types_from_msg, get_typestore

from examples.report import save_csv


def replay(path, out):
    store = get_typestore(Stores.ROS2_JAZZY)
    for name in ("VehicleOdometry", "VehicleStatus"):
        msg = Path(".deps/observer/msg") / (name + ".msg")
        store.register(get_types_from_msg(msg.read_text(), "px4_msgs/msg/" + name))
    poses = []
    depth = []
    status = []
    rejected = 0
    # rosbag2 recordings can include embedded message definitions. Validate PX4
    # CDR against the exact definitions generated from the simulator revision.
    from rosbags.rosbag2 import Reader

    with Reader(path) as reader:
        for conn, _, raw in reader.messages():
            msg = store.deserialize_cdr(raw, conn.msgtype)
            if conn.topic == "/fmu/out/vehicle_odometry":
                if (
                    msg.pose_frame != 1
                    or not np.isfinite(msg.position).all()
                    or not np.isclose(np.linalg.norm(msg.q), 1, atol=1e-5)
                ):
                    rejected += 1
                    continue
                p = ENU_NED @ msg.position
                q = convert_attitude(np.roll(msg.q, -1))
                poses.append(
                    {
                        "stamp_us": int(msg.timestamp_sample),
                        "x": p[0],
                        "y": p[1],
                        "z": p[2],
                        "qx": q[0],
                        "qy": q[1],
                        "qz": q[2],
                        "qw": q[3],
                        "reset": int(msg.reset_counter),
                    }
                )
            elif conn.topic == "/depth_camera":
                z = depth_image(msg)
                depth.append(
                    {
                        "stamp_ns": stamp_ns(msg),
                        "valid_fraction": float(np.isfinite(z).mean()),
                    }
                )
            elif conn.topic == "/fmu/out/vehicle_status_v4":
                status.append(int(msg.arming_state))
    if not poses or not depth or not status:
        raise ValueError("missing stream")
    out.mkdir(parents=True)
    save_csv(out / "odometry_enu.csv", poses)
    save_csv(out / "depth.csv", depth)
    result = {
        "mode": "offline sampled SITL",
        "odometry": len(poses),
        "rejected_poses": rejected,
        "depth_frames": len(depth),
        "status_count": len(status),
        "arming_states": sorted(set(status)),
        "coverage": None,
        "time_alignment": "sensor sim time and PX4 synchronized epoch kept separate",
    }
    (out / "summary.json").write_text(json.dumps(result, indent=2))
    print(result)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("bag", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    replay(args.bag, args.out)
