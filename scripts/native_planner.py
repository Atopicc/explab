"""Run a selected upstream planner in its own ROS domain or legacy ROS master."""

import base64
import json
import os
import socket
import sys
import time
from contextlib import ExitStack
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from probe_ros import process


def launch(name, ws, out):
    if name == "TARE":
        # The default 60 cm lattice misses office doors. Keep TARE's
        # global/local solvers and use finer sampling in the same XY plane.
        root = ET.Element("launch")
        node = ET.SubElement(
            root,
            "node",
            pkg="tare_planner",
            type="tare_planner_node",
            name="tare_planner_node",
            ns="sensor_coverage_planner",
            output="screen",
        )
        ET.SubElement(
            node,
            "rosparam",
            command="load",
            file="$(find tare_planner)/config/indoor.yaml",
        )
        ET.SubElement(node, "rosparam").text = json.dumps(
            {
                "viewpoint_manager/number_x": 50,
                "viewpoint_manager/number_y": 50,
                "viewpoint_manager/resolution_x": 0.4,
                "viewpoint_manager/resolution_y": 0.4,
                "kViewPointCollisionMargin": 0.35,
                "kMinAddPointNumSmall": 8,
                "kMinAddPointNumBig": 12,
                "kMinAddFrontierPointNum": 4,
                "kFrontierClusterMinSize": 4,
                "kLookAheadDistance": 2.0,
                "kExtendWayPoint": False,
                "kSensorRange": 6.0,
                "kCellCoveredToExploringThr": 3,
            }
        )
        path = out / "planner.launch"
        ET.ElementTree(root).write(path)
        return [str(path)]
    path = out / "planner.launch"
    if name == "FALCON":
        from research_ros import launch_falcon

        tree = ET.parse(launch_falcon(out)[0])
        root = tree.getroot()
        root.remove(root.find("node[@pkg='poscmd_2_odom']"))
        for mode, budget in (("fast", 0.12), ("default", 0.25), ("slow", 0.4)):
            ET.SubElement(
                root,
                "param",
                name="/exploration_manager/fsm/replan_duration_" + mode,
                value=str(budget),
                type="double",
            )
        for param in root.findall("param"):
            k = param.get("name")
            if k.startswith("/map_config/map_size/"):
                kind, edge, axis = k.rsplit("/", 1)[-1].split("_")
                lo, hi = {"x": (-30.0, 30.0), "y": (-23.0, 24.0), "z": (0.0, 3.0)}[axis]
                margin = 1.0 if kind == "map" else 0.0
                param.set("value", str(lo - margin if edge == "min" else hi + margin))
            if k in ("/map_config/init_x", "/map_config/init_y"):
                param.set("value", "-8.0" if k.endswith("x") else "6.0")
        ET.SubElement(
            root,
            "param",
            name="/uav_model/dynamics_parameters/max_linear_velocity",
            value="0.4",
        )
    else:
        epic = name == "EPIC"
        folder = (
            ws
            / "src"
            / ("global_planner" if epic else name.lower() + "_planner")
            / "exploration_manager/launch"
        )
        tree = ET.parse(folder / ("garage.launch" if epic else "exploration.launch"))
        root = tree.getroot()
        root.remove(root.findall("include")[-1])
        if epic:
            for key, value in [
                ("box_0/down", [-30.0, -23.0, 0.0]),
                ("box_0/up", [30.0, 24.0, 3.0]),
                ("MaxVelMag", 0.55),
                ("bubble_topo/min_x", 0.4),
                ("bubble_topo/min_y", 0.4),
                ("bubble_topo/bubble_min_radius", 0.41),
                ("bubble_astar/safe_distance", 0.4),
                ("DilateRadiusSoft", 0.47),
                ("DilateRadiusHard", 0.4),
                ("FrontierManager/cell_size", 0.25),
                ("FrontierManager/cluster_min_size", 0.65),
                ("FrontierManager/cluster_min_radius", 0.65),
                ("FrontierManager/cluster_minmum_point_num", 3),
                ("FrontierManager/good_observation_trust_length", 6.0),
                ("FrontierManager/update_length", 9.0),
                ("ViewpointManager/sample_pillar_min_height", 1.1),
                ("ViewpointManager/sample_pillar_max_height", 1.9),
                ("ViewpointManager/sample_pillar_min_radius", 0.8),
                ("ViewpointManager/sample_pillar_max_radius", 2.5),
                ("lidar_perception/fov_viewpoint_down", -30.0),
                ("lidar_perception/fov_viewpoint_up", 45.0),
                ("lidar_perception/lidar_pitch", 0.0),
                ("lidar_perception/fov_down", -30.0),
                ("lidar_perception/fov_up", 45.0),
            ]:
                ET.SubElement(
                    root, "rosparam", param="/exploration_node/" + key
                ).text = json.dumps(value)
        else:
            if name in ("FAEP", "FUEL"):
                ET.SubElement(
                    root, "rosparam", param="/exploration_node/explab_launch_center"
                ).text = "[-8.0,6.0,1.5]"
            if name in ("FUEL", "FAEP"):
                # Allow for X500 tracking lag at the office doorways.
                for key in (
                    "sdf_map/obstacles_inflation",
                    "manager/clearance_threshold",
                ):
                    ET.SubElement(
                        root,
                        "param",
                        name="/exploration_node/" + key,
                        value="0.39" if name == "FAEP" else "0.49",
                        type="double",
                    )
            # Interior doors yield smaller visible clusters than the garage.
            for key, value in {
                "cluster_min": 45,
                "min_visib_num": 6,
                "candidate_rmin": 0.8,
                "candidate_rmax": 2.6,
                "candidate_rnum": 5,
                "min_candidate_clearance": 0.49 if name == "FAEP" else 0.3,
                "candidate_dphi": 0.174532925,
            }.items():
                ET.SubElement(
                    root, "rosparam", param="/exploration_node/frontier/" + key
                ).text = json.dumps(value)
            params = {
                "init_x": -8.0,
                "init_y": 6.0,
                "init_z": 1.5,
                "map_size_x": 64.0,
                "map_size_y": 52.0,
                "map_size_z": 6.0,
                "fx": 80.0,
                "fy": 80.0,
                "cx": 80.0,
                "cy": 60.0,
                "max_vel": 0.4,
                "max_acc": 1.0,
            }
            for axis, lo, hi in zip("xyz", [-30, -23, 0], [30, 24, 3]):
                for end, val in [("min", lo), ("max", hi)]:
                    params[
                        f"box_{end}_{axis}" if name == "FUEL" else f"box_{axis}_{end}"
                    ] = val
            for arg in root.findall(".//arg"):
                if arg.get("name") in params and not arg.get("value", "").startswith(
                    "$"
                ):
                    arg.set("value", str(params[arg.get("name")]))
    tree.write(path)
    return [str(path)]


def main(name, out, ws):
    jazzy = os.environ.get("EXPLAB_ROS") == "2"
    if jazzy:
        from jazzy_planner import (
            quaternion_from_matrix,
            quaternion_matrix,
            record_nodes,
            start,
        )
    else:
        from tf.transformations import quaternion_from_matrix, quaternion_matrix

        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            port = sock.getsockname()[1]
        os.environ.update(
            ROS_MASTER_URI=f"http://127.0.0.1:{port}",
            ROS_IP="127.0.0.1",
            ROS_HOSTNAME="127.0.0.1",
            ROS_HOME=str(out / "ros"),
            OMP_NUM_THREADS="2",
            OPENBLAS_NUM_THREADS="1",
        )
        import rospy
    from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped
    from nav_msgs.msg import Odometry
    from nav_msgs.msg import Path as Route
    from sensor_msgs.msg import Image, PointCloud2, PointField

    tare = name == "TARE"
    falcon = name == "FALCON"
    cloud = name in ("TARE", "EPIC")
    args = launch(name, ws, out)
    with ExitStack() as stack:
        if jazzy:
            node, children = start(stack, name, ws, out, args[0])

            def pub(topic, kind):
                return node.create_publisher(kind, topic, 2)

            def connected(pub):
                return pub.get_subscription_count()
        else:

            def connected(pub):
                return pub.get_num_connections()

            core = stack.enter_context(
                process(["roscore", "-p", str(port)], out / "master.log")
            )
            for _ in range(120):
                try:
                    with socket.create_connection(("127.0.0.1", port), timeout=0.1):
                        break
                except OSError:
                    time.sleep(0.1)
            else:
                raise TimeoutError("master")
            rospy.init_node("explab_sitl", disable_signals=True)

            def pub(topic, kind):
                return rospy.Publisher(topic, kind, queue_size=2)

        odom = pub(
            {
                "TARE": "/state_estimation_at_scan",
                "EPIC": "/quad_0/lidar_slam/odom",
                "FALCON": "/uav_simulator/odometry",
            }.get(name, "/state_ukf/odom"),
            Odometry,
        )
        scan = pub(
            {
                "TARE": "/registered_scan",
                "EPIC": "/quad0_pcl_render_node/cloud",
                "FALCON": "/uav_simulator/depth_image",
            }.get(name, "/pcl_render_node/depth"),
            PointCloud2 if cloud else Image,
        )
        if tare:
            terrain = [
                pub(t, PointCloud2) for t in ("/terrain_map", "/terrain_map_ext")
            ]
        else:
            if jazzy:
                from explab_planners.msg import PositionCommand
            else:
                from quadrotor_msgs.msg import PositionCommand

            goal = pub(
                "/move_base_simple/goal" if falcon else "/waypoint_generator/waypoints",
                PoseStamped if falcon else Route,
            )
        if not cloud:
            pose = pub(
                "/uav_simulator/sensor_pose"
                if falcon
                else "/pcl_render_node/sensor_pose",
                TransformStamped if falcon else PoseStamped,
            )
        received_odom = False
        latest = None

        def callback(msg):
            nonlocal latest
            v = msg.point if tare else msg.position
            if tare and not received_odom:
                return  # Ignore pre-odometry startup targets.
            vals = [v.x, v.y, v.z, 0.0 if tare else msg.yaw]
            if not cloud and os.getenv("EXPLAB_FEEDFORWARD"):
                vals.extend([msg.velocity.x, msg.velocity.y, msg.velocity.z])
            if np.isfinite(vals).all():
                latest = (time.monotonic(), vals)

        if jazzy:
            node.create_subscription(
                PointStamped if tare else PositionCommand,
                "/way_point" if tare else "/planning/pos_cmd",
                callback,
                1,
            )
        else:
            rospy.Subscriber(
                "/way_point" if tare else "/planning/pos_cmd",
                PointStamped if tare else PositionCommand,
                callback,
                queue_size=1,
            )
            proc = stack.enter_context(
                process(["roslaunch", "--wait", *args], out / "launch.log")
            )
            children = [proc, core]
        for _ in range(250):
            if connected(scan) and connected(odom):
                break
            if any(child.poll() is not None for child in children):
                raise RuntimeError("launch failed")
            time.sleep(0.1)
        else:
            raise TimeoutError("missing subscribers")
        if jazzy:
            record_nodes(out, children)
        view = None
        if jazzy and os.getenv("EXPLAB_GUI"):
            from live_view import View

            view = View(node)
        print("ready")
        for i, line in enumerate(sys.stdin):
            if i == 0:
                latest = None  # Discard initialization commands issued before any observation.
            if any(child.poll() is not None for child in children) or not connected(
                scan
            ):
                raise RuntimeError("planner died")
            _ts, _pt, p, q, ned, *payload = json.loads(line)
            stamp = node.get_clock().now().to_msg() if jazzy else rospy.Time.now()
            shift = np.array([30.0, 23.0, 0.0])
            if cloud:
                (_, p, q), nx, ny, x0, dx, y0, dy, encoded = payload
            else:
                encoded = payload[0]
            p = np.array(p) - shift
            mat = quaternion_matrix(q)
            rot = mat[:3, :3].copy()
            msg = Odometry()
            msg.header.stamp = stamp
            msg.header.frame_id = "map" if tare else "world"
            pos = msg.pose.pose.position
            pos.x, pos.y, pos.z = p
            ori = msg.pose.pose.orientation
            ori.x, ori.y, ori.z, ori.w = q
            vel = msg.twist.twist.linear
            vel.x, vel.y, vel.z = ned[1], ned[0], -ned[2]
            odom.publish(msg)
            received_odom = True
            a = np.frombuffer(base64.b64decode(encoded), "<f4")
            if cloud:
                x, y = np.meshgrid(x0 + dx * np.arange(nx), y0 + dy * np.arange(ny))
                dirs = np.stack(
                    [np.cos(x) * np.cos(y), np.sin(x) * np.cos(y), np.sin(y)], -1
                ).reshape(-1, 3)
                from office_sensors import hits

                keep = hits(a.reshape(ny, nx), 12 if tare else 21.9).ravel()
                local = dirs[keep] * a[keep, None] + [0.12, 0.03, 0.322]
                # Rotor tips appear as intermittent hits at body z = 0.295 m.
                rotor = (abs(local[:, 2] - 0.295) < 0.025) & (
                    np.linalg.norm(local[:, :2], axis=1) < 0.45
                )
                pts = p + local[~rotor] @ rot.T

                def points(data, header=msg.header):
                    arr = np.column_stack([data, data[:, 2]]).astype("<f4")
                    return PointCloud2(
                        header=header,
                        height=1,
                        width=len(arr),
                        fields=[
                            PointField(name=k, offset=4 * j, datatype=7, count=1)
                            for j, k in enumerate(["x", "y", "z", "intensity"])
                        ],
                        point_step=16,
                        row_step=16 * len(arr),
                        data=arr.tobytes(),
                        is_dense=True,
                    )

                if tare:
                    surface = points(pts[pts[:, 2] < 2.2])
                    for t in terrain:
                        t.publish(surface)
                scan.publish(points(pts))
            else:
                mat[:3, :3] = rot @ np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
                tf = TransformStamped() if falcon else PoseStamped()
                tf.header = msg.header
                if falcon:
                    tf.child_frame_id = "camera"
                    pos, ori = tf.transform.translation, tf.transform.rotation
                else:
                    pos, ori = tf.pose.position, tf.pose.orientation
                pos.x, pos.y, pos.z = p + rot @ [0.13233, 0, 0.26078]
                ori.x, ori.y, ori.z, ori.w = quaternion_from_matrix(mat)
                pose.publish(tf)
                depth = np.rint(1000 * np.clip(np.nan_to_num(a, nan=0.0), 0, 8)).astype(
                    "<u2"
                )
                scan.publish(
                    Image(
                        header=msg.header,
                        height=120,
                        width=160,
                        encoding="16UC1",
                        step=320,
                        data=depth.tobytes(),
                    )
                )
            if not tare and (
                i == 10
                or (
                    (falcon or (jazzy and name in ("FAEP", "FUEL") and i <= 40))
                    and i > 10
                    and i % 10 == 0
                )
            ):
                trigger = PoseStamped(header=msg.header)
                trigger.pose.position.z = 1.0
                trigger.pose.orientation.w = 1.0
                goal.publish(
                    trigger if falcon else Route(header=msg.header, poses=[trigger])
                )
            current = latest
            target = (
                current[1]
                if current
                and time.monotonic() - current[0] < (2 if tare else 0.5)
                and (tare or i > 10)
                else None
            )
            print(json.dumps(target))
            if view:
                if not cloud:
                    v, u = np.mgrid[0:120:3, 0:160:3]
                    d = np.nan_to_num(a.reshape(120, 160)[v, u], posinf=0, neginf=0)
                    local = np.stack([d, (80 - u) * d / 80, (60 - v) * d / 80], -1)
                    pts = (
                        p
                        + (
                            local[np.isfinite(d) & (d > 0.3) & (d < 8)]
                            + [0.13233, 0, 0.26078]
                        )
                        @ rot.T
                    )
                mount = [0.12, 0.03, 0.322] if cloud else [0.13233, 0, 0.26078]
                view.update(msg, pts, target, p + rot @ mount)


if __name__ == "__main__":
    main(sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3]))
