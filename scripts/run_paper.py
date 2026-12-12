"""Run one native ROS 1 simulator with a private master and record observation evidence."""

import argparse
import json
import os
import socket
import threading
import time
from contextlib import ExitStack
from pathlib import Path

from probe_ros import process


def main():
    p = argparse.ArgumentParser()
    p.add_argument("paper", choices=["FUEL", "FAEP", "EPIC"])
    p.add_argument("out", type=Path)
    p.add_argument("--seconds", type=int, default=20)
    p.add_argument("--common", action="store_true")
    a = p.parse_args()
    a.out.mkdir(parents=True)
    with socket.socket() as port:
        port.bind(("127.0.0.1", 0))
        num = port.getsockname()[1]
    os.environ.update(
        ROS_MASTER_URI=f"http://127.0.0.1:{num}",
        ROS_IP="127.0.0.1",
        ROS_HOSTNAME="127.0.0.1",
        ROS_HOME=str(a.out.resolve() / "ros"),
        OMP_NUM_THREADS="2",
        OPENBLAS_NUM_THREADS="1",
    )
    import rosbag
    import rospy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from nav_msgs.msg import Path as Route
    from quadrotor_msgs.msg import PositionCommand
    from sensor_msgs.msg import Image, PointCloud2

    fuel = a.paper in ("FUEL", "FAEP")
    odom = "/state_ukf/odom" if fuel else "/quad_0/lidar_slam/odom"
    cloud = "/pcl_render_node/depth" if fuel else "/quad0_pcl_render_node/cloud"
    launch = (
        ["exploration_manager", "exploration.launch"]
        if fuel
        else ["epic_planner", "garage.launch"]
    )
    if a.common:
        if not fuel:
            p.error("common launch supports FUEL and FAEP")
        launch = ["exploration_manager", "common.launch"]
    with ExitStack() as stack:
        core = stack.enter_context(
            process(["roscore", "-p", str(num)], a.out / "core.log")
        )
        for _ in range(100):
            try:
                with socket.create_connection(("127.0.0.1", num), timeout=0.1):
                    break
            except OSError:
                time.sleep(0.1)
            if core.poll() != None:
                raise RuntimeError("master failed")
        else:
            raise TimeoutError("master")
        rospy.init_node("explab_recorder", disable_signals=True)
        proc = stack.enter_context(
            process(["roslaunch", "--wait", *launch], a.out / "launch.log")
        )
        bag = stack.enter_context(rosbag.Bag(str(a.out / "native.bag"), "w"))
        counts = {odom: 0, cloud: 0, "/planning/pos_cmd": 0}
        last = {}
        lock = threading.Lock()

        def record(msg, topic):
            with lock:
                if bag._file is None:
                    return
                now = time.monotonic()
                every = 0.45 if topic == cloud else 0.04
                if now - last.get(topic, 0) < every:
                    return
                if topic == cloud and not msg.data:
                    return
                bag.write(topic, msg)
                counts[topic] += 1
                last[topic] = now

        subs = [
            rospy.Subscriber(
                t, k, record, callback_args=t, queue_size=2, buff_size=16777216
            )
            for t, k in [
                (odom, Odometry),
                (cloud, Image if fuel else PointCloud2),
                ("/planning/pos_cmd", PositionCommand),
            ]
        ]
        pub = rospy.Publisher("/waypoint_generator/waypoints", Route, queue_size=1)
        start = time.monotonic()
        triggered = None
        while time.monotonic() - start < a.seconds + 45:
            if proc.poll() != None or core.poll() != None:
                break
            if (
                triggered is None
                and time.monotonic() - start > 8
                and counts[odom] >= 60
                and counts[cloud] >= 2
                and pub.get_num_connections()
            ):
                msg = Route()
                msg.header.stamp = rospy.Time.now()
                msg.header.frame_id = "world"
                pose = PoseStamped(header=msg.header)
                pose.pose.position.z = 1.0
                pose.pose.orientation.w = 1.0
                msg.poses = [pose]
                pub.publish(msg)
                triggered = time.monotonic()
            if triggered and time.monotonic() - triggered >= a.seconds:
                break
            time.sleep(0.2)
        for sub in subs:
            sub.unregister()
        with lock:
            bag.close()
        report = {
            "paper": a.paper,
            "common": a.common,
            "odometry": odom,
            "cloud": cloud,
            "counts": counts,
            "topics": rospy.get_published_topics(),
            "triggered": triggered is not None,
        }
        (a.out / "native.json").write_text(json.dumps(report, indent=2))
        print(counts, flush=True)
        rospy.signal_shutdown("done")
        if not triggered or not all(counts.values()):
            raise SystemExit("incomplete native evidence")


if __name__ == "__main__":
    main()
