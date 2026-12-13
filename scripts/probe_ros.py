"""Measure a simulated, stationary camera in a private ROS/Gazebo domain."""

import argparse
import json
import os
import signal
import subprocess
import time
from contextlib import ExitStack, contextmanager
from pathlib import Path

import numpy as np


@contextmanager
def process(cmd, path, *, cwd=None, check=False):
    with path.open("x") as f:
        proc = subprocess.Popen(
            cmd, cwd=cwd, stdout=f, stderr=subprocess.STDOUT, start_new_session=True
        )
        try:
            yield proc
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(6)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
            if check and proc.returncode != 0:
                raise subprocess.CalledProcessError(proc.returncode, cmd)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("scene", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--seconds", type=float, default=30)
    a = p.parse_args()
    a.out.mkdir(parents=True)
    os.environ.update(
        GZ_PARTITION=f"explab_{os.getpid()}",
        GZ_IP="127.0.0.1",
        ROS_DOMAIN_ID=str(20 + os.getpid() % 70),
        ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
    )
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import CameraInfo, Image

    rclpy.init()
    node = rclpy.create_node("explab_probe")
    times = []
    centers = []
    info = {}
    clock = []

    def ns(t):
        return int(t.sec) * 10**9 + t.nanosec

    def image(msg):
        if msg.encoding != "32FC1" or msg.is_bigendian:
            raise ValueError("expected little-endian float depth")
        z = np.ndarray(
            (msg.height, msg.width), dtype="<f4", buffer=msg.data, strides=(msg.step, 4)
        )
        centers.append(float(z[msg.height // 2, msg.width // 2]))
        times.append(ns(msg.header.stamp))
        info["frame"] = msg.header.frame_id
        info["encoding"] = msg.encoding

    def calibration(msg):
        info.update(k=list(msg.k), width=msg.width, height=msg.height)

    for kind, topic, cb in [
        (Image, "/explab/depth", image),
        (CameraInfo, "/explab/camera_info", calibration),
        (Clock, "/clock", lambda m: clock.append(ns(m.clock))),
    ]:
        node.create_subscription(kind, topic, cb, qos_profile_sensor_data)
    bridge = Path(os.environ["CONDA_PREFIX"]) / "lib/ros_gz_bridge/parameter_bridge"
    with ExitStack() as stack:
        stack.callback(rclpy.shutdown)
        stack.callback(node.destroy_node)
        b = stack.enter_context(
            process(
                [
                    str(bridge),
                    "/explab/depth@sensor_msgs/msg/Image[gz.msgs.Image",
                    "/explab/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                ],
                a.out / "bridge.log",
            )
        )
        g = stack.enter_context(
            process(
                [
                    "gz",
                    "sim",
                    "-s",
                    "-r",
                    "--headless-rendering",
                    str(a.scene.resolve()),
                ],
                a.out / "gazebo.log",
            )
        )
        begin = time.monotonic()
        first = None
        while time.monotonic() - begin < a.seconds + 25:
            if b.poll() != None or g.poll() != None:
                break
            rclpy.spin_once(node, timeout_sec=0.25)
            if times and first is None:
                first = time.monotonic()
            if (
                first
                and time.monotonic() - first >= a.seconds
                and times[-1] - times[0] >= a.seconds * 1e9
            ):
                break
        elapsed = time.monotonic() - first if first else 0
        span = (times[-1] - times[0]) / 1e9 if times else 0
        drops = int(np.maximum(0, np.rint(np.diff(times) / 1e8) - 1).sum())
        info.update(
            samples=len(times),
            wall_seconds=elapsed,
            simulation_seconds=span,
            rate_hz=(len(times) - 1) / span if span else None,
            missing_fraction=drops / max(len(times) + drops, 1),
            clock_samples=len(clock),
            median_center_m=float(np.median(centers)) if centers else None,
        )
        np.savez(a.out / "depth_samples.npz", stamp=times, center=centers, clock=clock)
        print(info)
        (a.out / "summary.json").write_text(json.dumps(info, indent=2))
        if not (
            len(clock) > 1
            and "k" in info
            and span >= a.seconds
            and elapsed >= a.seconds
            and np.all(np.diff(times) > 0)
            and np.isfinite(centers).all()
            and abs(info["median_center_m"] - 5) < 0.05
        ):
            raise SystemExit("incomplete or inconsistent sensor evidence")


if __name__ == "__main__":
    main()
