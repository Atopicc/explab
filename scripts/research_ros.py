"""Private ROS 1 master and simulated EXPLAB sensor feedback only."""

import argparse
import json
import os
import socket
import time
import xml.etree.ElementTree as ET
from contextlib import ExitStack
from pathlib import Path

import numpy as np
from explab_framework.research import camera, depth, ground_step, lidar, raycast, rooms
from probe_ros import process


def launch_falcon(out):
    folder = Path(".deps/research/FALCON-ws/src/falcon_planner/exploration_manager")
    (folder / "log").mkdir(exist_ok=True)
    tree = ET.parse(folder / "launch/exploration.launch")
    root = tree.getroot()
    root.find("arg[@name='map_name']").set("default", "classical_office")
    group = root.find("group")
    root.append(group.find("node[@pkg='poscmd_2_odom']"))
    root.remove(group)
    params = {
        "map_config/init_x": 4,
        "map_config/init_y": 8,
        "map_config/init_z": 1.5,
        "voxel_mapping/skip_pixel": 1,
    }
    for key in ["dx", "dy", "dz"]:
        params["traj_server/init_" + key] = 0
    for axis, size in zip("xyz", [24, 16, 3]):
        for kind, margin in [("map", 1), ("box", 0), ("vbox", 0)]:
            for end, val in [("min", -margin), ("max", size + margin)]:
                params[f"map_config/map_size/{kind}_{end}_{axis}"] = val
    for key, value in {
        "fx": 80,
        "fy": 80,
        "cx": 80,
        "cy": 60,
        "image_width": 160,
        "image_height": 120,
    }.items():
        prefix = "camera_intrinsics/" if len(key) == 2 else ""
        params["uav_model/sensing_parameters/" + prefix + key] = value
    for key, value in params.items():
        ET.SubElement(
            root,
            "param",
            name="/" + key,
            value=str(float(value))
            if key != "voxel_mapping/skip_pixel" and "image_" not in key
            else str(value),
        )
    path = out.resolve() / "sim.launch"
    tree.write(path)
    return [str(path)]


def xyz(v):
    return np.array([v.x, v.y, v.z])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("agent", choices=["TARE", "FALCON"])
    parser.add_argument("out", type=Path)
    parser.add_argument("--seconds", type=float, default=20)
    parser.add_argument("--seed", type=int, default=0)
    a = parser.parse_args()
    out = a.out
    out.mkdir(parents=True)
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    os.environ.update(
        ROS_MASTER_URI=f"http://127.0.0.1:{port}",
        ROS_IP="127.0.0.1",
        ROS_HOSTNAME="127.0.0.1",
        ROS_HOME=str(out.resolve() / "ros"),
        OMP_NUM_THREADS="2",
        OPENBLAS_NUM_THREADS="1",
    )
    import rosbag
    import rospy
    from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image, PointCloud2, PointField
    from tf.transformations import quaternion_from_matrix, quaternion_matrix

    ground = a.agent == "TARE"
    scene = rooms(a.seed)
    p = np.array([4.0, 8.0, 1.5])
    dirs = lidar() if ground else camera()
    launch = (
        ["tare_planner", "explore_indoor.launch", "rviz:=false"]
        if ground
        else launch_falcon(out)
    )
    state = {}
    rows = []
    actions = []
    blocked = 0
    with ExitStack() as stack:
        core = stack.enter_context(
            process(["roscore", "-p", str(port)], out / "master.log")
        )
        for _ in range(100):
            try:
                with socket.create_connection(("127.0.0.1", port), timeout=0.1):
                    break
            except OSError:
                time.sleep(0.1)
            if core.poll() is not None:
                raise RuntimeError("master failed")
        else:
            raise TimeoutError("master")
        rospy.init_node("explab_research", disable_signals=True)
        bag = stack.enter_context(rosbag.Bag(str(out / "sample.bag"), "w"))

        def pub(topic, kind):
            return rospy.Publisher(topic, kind, queue_size=2)

        def output(msg):
            v = xyz(msg.point if ground else msg.position)
            if np.isfinite(v).all():
                state["target"] = v
                actions.append([time.monotonic() - start, *v])

        start = time.monotonic()
        if ground:
            odom = pub("/state_estimation_at_scan", Odometry)
            scan = pub("/registered_scan", PointCloud2)
            terrain = pub("/terrain_map", PointCloud2)
            ext = pub("/terrain_map_ext", PointCloud2)
            rospy.Subscriber("/way_point", PointStamped, output)
        else:
            from quadrotor_msgs.msg import PositionCommand

            rospy.Subscriber("/planning/pos_cmd", PositionCommand, output)
            rospy.Subscriber(
                "/uav_simulator/odometry", Odometry, lambda msg: state.update(odom=msg)
            )
            pose = pub("/uav_simulator/sensor_pose", TransformStamped)
            scan = pub("/uav_simulator/depth_image", Image)
            goal = pub("/move_base_simple/goal", PoseStamped)
        proc = stack.enter_context(
            process(["roslaunch", "--wait", *launch], out / "launch.log")
        )
        for _ in range(150):
            if scan.get_num_connections() and (ground or "odom" in state):
                break
            if proc.poll() is not None:
                raise RuntimeError("planner exited")
            time.sleep(0.1)
        else:
            raise TimeoutError("no planner subscriber")
        previous = time.monotonic()
        end = previous + a.seconds
        lost = False
        while time.monotonic() < end:
            now = time.monotonic()
            if proc.poll() is not None or not scan.get_num_connections():
                lost = True
                break
            stamp = rospy.Time.now()
            R = np.eye(3)
            if ground:
                p, rejected = ground_step(
                    scene, p, state.get("target", p), min(0.2, now - previous)
                )
                blocked += rejected
                msg = Odometry()
                msg.header.stamp = stamp
                msg.header.frame_id = "map"
                (
                    msg.pose.pose.position.x,
                    msg.pose.pose.position.y,
                    msg.pose.pose.position.z,
                ) = p
                msg.pose.pose.orientation.w = 1
                odom.publish(msg)
                r, hit, _ = raycast(scene.mesh, p, dirs, 12.0)
                pts = p + dirs[hit] * r[hit, None]
                data = np.column_stack([pts, pts[:, 2]]).astype("<f4")
                sample = PointCloud2(
                    header=msg.header,
                    height=1,
                    width=len(data),
                    fields=[
                        PointField(k, 4 * i, 7, 1)
                        for i, k in enumerate(["x", "y", "z", "intensity"])
                    ],
                    point_step=16,
                    row_step=16 * len(data),
                    data=data.tobytes(),
                    is_dense=True,
                )
                low = data[data[:, 2] < 2.2]
                surface = PointCloud2(
                    header=msg.header,
                    height=1,
                    width=len(low),
                    fields=sample.fields,
                    point_step=16,
                    row_step=16 * len(low),
                    data=low.tobytes(),
                    is_dense=True,
                )
                terrain.publish(surface)
                ext.publish(surface)
            else:
                msg = state["odom"]
                p = xyz(msg.pose.pose.position)
                q = msg.pose.pose.orientation
                mat = quaternion_matrix([q.x, q.y, q.z, q.w])
                R = mat[:3, :3] @ np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
                mat[:3, :3] = R
                tf = TransformStamped()
                tf.header.stamp = stamp
                tf.header.frame_id = "world"
                tf.child_frame_id = "camera"
                (
                    tf.transform.translation.x,
                    tf.transform.translation.y,
                    tf.transform.translation.z,
                ) = p
                rot = tf.transform.rotation
                rot.x, rot.y, rot.z, rot.w = quaternion_from_matrix(mat)
                pose.publish(tf)
                sample = Image(
                    height=120,
                    width=160,
                    encoding="16UC1",
                    step=320,
                    data=depth(scene.mesh, p, R, dirs).tobytes(),
                )
                sample.header.stamp = stamp
                sample.header.frame_id = "camera"
                if now - start > 5 and len(rows) % 10 == 0:
                    goal.publish(PoseStamped(header=tf.header))
            scan.publish(sample)
            if len(rows) % 10 == 0:
                bag.write(scan.name, sample, stamp)
                bag.write(
                    "/state_estimation_at_scan"
                    if ground
                    else "/uav_simulator/odometry",
                    msg,
                    stamp,
                )
                if not ground:
                    bag.write(pose.name, tf, stamp)
            rows.append([now - start, *p, *R.ravel()])
            previous = now
            time.sleep(max(0, 0.1 - (time.monotonic() - now)))
        rospy.signal_shutdown("end simulated run")
    np.savez_compressed(out / "trace.npz", poses=rows, actions=actions)
    (out / "manifest.json").write_text(
        json.dumps(
            {
                "agent": a.agent,
                "seed": a.seed,
                "world": "two_rooms",
                "scale": [4, 4, 1],
                "rejected_steps": blocked,
                "seconds": a.seconds,
                "lost_planner": lost,
            },
            indent=2,
        )
    )
    if lost:
        raise RuntimeError("lost planner, partial trace saved")
    if not actions or len(rows) < 2:
        raise RuntimeError("no planner output")


if __name__ == "__main__":
    main()
