"""Start an isolated, unarmed PX4 simulator and record telemetry only."""

import json
import os
import socket
import subprocess
import sys
import time
from contextlib import ExitStack
from pathlib import Path

from probe_ros import process


def prepare(out, scene_path=None):
    out = out.resolve()
    out.mkdir(parents=True)
    (out / "rootfs").mkdir()
    root = Path(".deps").resolve()
    build = root / "PX4-Autopilot/build/px4_sitl_default"
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", 0))
        port = str(sock.getsockname()[1])
    os.environ.update(
        GZ_PARTITION=f"explab_sitl_{os.getpid()}",
        GZ_IP="127.0.0.1",
        ROS_DOMAIN_ID=str(30 + os.getpid() % 50),
        ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
        PX4_UXRCE_DDS_NS="",
        PX4_UXRCE_DDS_PORT=port,
        PX4_GZ_STANDALONE="1",
        PX4_GZ_WORLD="default",
        PX4_SIM_MODEL="gz_x500_depth",
        HEADLESS="1",
    )
    config = Path(os.environ["GZ_SIM_SERVER_CONFIG_PATH"])
    # These two optional video and flow plugins are unrelated to the depth stream.
    filtered = out / "server.config"
    filtered.write_text(
        "".join(
            line
            for line in config.read_text().splitlines(True)
            if "libGstCameraSystem" not in line and "libOpticalFlowSystem" not in line
        )
    )
    os.environ["GZ_SIM_SERVER_CONFIG_PATH"] = str(filtered)
    world = Path(os.environ["PX4_GZ_WORLDS"]) / "default.sdf"
    if scene_path:
        from xml.etree import ElementTree as ET

        tree = ET.parse(world)
        scene = ET.parse(scene_path)
        room = scene.find("./world/model[@name='room']")
        if room is None:
            raise ValueError("missing room geometry")
        tree.find("world").append(room)
        tree.find("world/physics/real_time_factor").text = "0.5"
        tree.find("world/physics/real_time_update_rate").text = "125"
        world = out / "shared.sdf"
        tree.write(world)
        os.environ["PX4_GZ_MODEL_POSE"] = "1,2,0.1,0,0,0"
    return root, build, port, world


def main(out):
    out = out.resolve()
    root, build, port, world = prepare(out, sys.argv[2] if len(sys.argv) > 2 else None)
    import numpy as np
    import rclpy
    import rosbag2_py as bag
    from px4_msgs.msg import VehicleOdometry, VehicleStatus
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import serialize_message
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import CameraInfo, Image

    rclpy.init()
    node = rclpy.create_node("explab_sitl_observer")
    stamps = {}
    meta = {
        "simulation": "PX4 v1.18.0 gz_x500_depth",
        "world": world.name,
        "depth_qos": "reliable keep_last 16",
        "timestamp_units": "ns, separate PX4 and Gazebo epochs",
    }
    writer = bag.SequentialWriter()
    writer.open(
        bag.StorageOptions(uri=str(out / "bag"), storage_id="sqlite3"),
        bag.ConverterOptions("cdr", "cdr"),
    )
    recorded_at = {}

    def callback(msg, topic):
        if isinstance(msg, Clock):
            t = msg.clock.sec * 10**9 + msg.clock.nanosec
        elif isinstance(msg, (Image, CameraInfo)):
            t = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if isinstance(msg, Image):
                if msg.encoding != "32FC1" or len(msg.data) != msg.height * msg.step:
                    return
                meta["encoding"] = msg.encoding
                z = np.frombuffer(msg.data, dtype="<f4")
                if len(stamps.get(topic, [])) % 20 == 0:
                    meta.setdefault("finite_depth_fractions", []).append(
                        float(np.isfinite(z).mean())
                    )
            else:
                meta["intrinsics"] = list(msg.k)
        else:
            t = int(msg.timestamp) * 1000
            if isinstance(msg, VehicleOdometry):
                meta["pose_frame"] = int(msg.pose_frame)
            if isinstance(msg, VehicleStatus):
                meta["arming_state"] = int(msg.arming_state)
            if (
                isinstance(msg, VehicleStatus)
                and msg.arming_state != VehicleStatus.ARMING_STATE_DISARMED
            ):
                raise RuntimeError("unexpected simulator state")
        stamps.setdefault(topic, []).append(t)
        if t - recorded_at.get(topic, -(10**10)) >= (
            500000000 if topic == "/depth_camera" else 50000000
        ):
            writer.write(topic, serialize_message(msg), time.time_ns())
            recorded_at[topic] = t

    topics = {
        "/fmu/out/vehicle_odometry": VehicleOdometry,
        "/fmu/out/vehicle_status_v4": VehicleStatus,
        "/clock": Clock,
        "/depth_camera": Image,
        "/camera_info": CameraInfo,
    }
    for topic, kind in topics.items():
        typename = kind.__module__.split(".")[0] + "/msg/" + kind.__name__
        writer.create_topic(
            bag.TopicMetadata(
                id=0, name=topic, type=typename, serialization_format="cdr"
            )
        )
        node.create_subscription(
            kind,
            topic,
            lambda msg, t=topic: callback(msg, t),
            16 if kind is Image else qos_profile_sensor_data,
        )
    with ExitStack() as stack:
        stack.callback(rclpy.shutdown)
        stack.callback(node.destroy_node)
        stack.callback(writer.close)

        def run(cmd, log):
            return stack.enter_context(process([str(s) for s in cmd], out / log))

        agent = run([root / "dds/bin/MicroXRCEAgent", "udp4", "-p", port], "agent.log")
        gz = run(["gz", "sim", "-s", "-r", "--headless-rendering", world], "gz.log")
        time.sleep(3)
        px = run(
            [build / "bin/px4", "-i", "7", "-d", build / "etc", "-w", out / "rootfs"],
            "px4.log",
        )
        bridge = run(
            [
                root / "jazzy/lib/ros_gz_bridge/parameter_bridge",
                "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                "/depth_camera@sensor_msgs/msg/Image[gz.msgs.Image",
                "/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            ],
            "bridge.log",
        )
        start = time.monotonic()
        while time.monotonic() - start < 115:
            if any(x.poll() is not None for x in [agent, gz, px, bridge]):
                break
            rclpy.spin_once(node, timeout_sec=0.2)
            if all(
                t in stamps and stamps[t][-1] - stamps[t][0] >= 30e9 for t in topics
            ):
                break
        (out / "gz-topics.txt").write_text(
            subprocess.check_output(["gz", "topic", "-l"], text=True, timeout=10)
        )
        (out / "discovery.json").write_text(
            json.dumps(
                {
                    topic: [
                        str(p.qos_profile)
                        for p in node.get_publishers_info_by_topic(topic)
                    ]
                    for topic in topics
                },
                indent=2,
            )
        )
        (out / "ros-final.json").write_text(
            json.dumps(node.get_topic_names_and_types(), indent=2)
        )
        for t, x in stamps.items():
            dt = (x[-1] - x[0]) / 1e9
            meta[t] = {
                "samples": len(x),
                "seconds": dt,
                "hz": (len(x) - 1) / dt if dt > 0 else None,
                "nonmonotonic": int((np.diff(x) <= 0).sum()),
            }
        if "/depth_camera" in stamps:
            missed = int(
                np.maximum(
                    np.rint(np.diff(stamps["/depth_camera"]) * 30 / 1e9) - 1, 0
                ).sum()
            )
            meta["depth_missing_fraction"] = missed / (
                missed + len(stamps["/depth_camera"])
            )
        (out / "timestamps.json").write_text(json.dumps(stamps))
        (out / "summary.json").write_text(json.dumps(meta, indent=2))
        print(meta, flush=True)
        if (
            not meta.get("finite_depth_fractions")
            or min(meta["finite_depth_fractions"]) <= 0
            or not all(t in meta and meta[t]["seconds"] >= 30 for t in topics)
        ):
            raise SystemExit("incomplete SITL telemetry")


if __name__ == "__main__":
    main(Path(sys.argv[1]))
