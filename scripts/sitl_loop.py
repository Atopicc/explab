"""Private X500 SITL process. No external endpoints or standalone command mode."""

import json
import os
import select
import subprocess
import sys
import time
from collections import deque
from contextlib import ExitStack
from pathlib import Path

import numpy as np
from probe_ros import process
from sitl_observe import prepare


def main(out, scene, steps):
    root, build, port, world = prepare(out, scene)
    instance = os.environ.get("EXPLAB_INSTANCE", "7")
    if instance not in ("6", "7", "8", "9"):
        raise ValueError("invalid SITL slot")
    os.environ["ROS_DOMAIN_ID"] = str(80 + int(instance))
    import shutil
    from xml.etree import ElementTree as ET

    native = sys.argv[4] if len(sys.argv) > 4 else None
    guard = native in ("FALCON", "FAEP", "FUEL") and "--guard" in sys.argv
    lidar = native in ("TARE", "EPIC") or guard
    if native:
        os.environ["PX4_GZ_MODEL_POSE"] = "22,29,0.1,0,0,0"
    physics = ET.parse(world)
    physics.find("world/physics/real_time_factor").text = "1"
    physics.find("world/physics/real_time_update_rate").text = "250"
    gui = os.getenv("EXPLAB_GUI") == "1"
    if gui and not native:
        # Small scenes end with the floor and ceiling boxes. Keep collisions
        # and show the ceiling only from inside the room.
        floor, ceiling = physics.findall(".//model[@name='room']/link")[-2:]
        floor.remove(floor.find("visual"))
        top = ceiling.find("visual")
        box = top.find("geometry/box")
        width, length, height = box.findtext("size").split()
        top.remove(top.find("geometry"))
        ET.SubElement(top, "pose").text = f"0 0 {-float(height) / 2} 3.14159265 0 0"
        ET.SubElement(top, "cast_shadows").text = "false"
        top.append(
            ET.fromstring(
                f"<geometry><plane><normal>0 0 1</normal><size>{width} {length}</size></plane></geometry>"
            )
        )
    if gui and native:
        visual = physics.find(".//model[@name='room']/link/visual")
        visual.find("geometry/mesh/uri").text = (
            (out.parent / "cutaway/office.stl").resolve().as_uri()
        )
        visual.append(
            ET.fromstring(
                "<material><ambient>0.22 0.38 0.52 1</ambient><diffuse>0.22 0.38 0.52 1</diffuse></material>"
            )
        )
        # The ground plane already renders the floor. The ceiling faces inward.
        physics.find(".//model[@name='room']/link").append(
            ET.fromstring("""
        <visual name="ceiling_inside">
          <pose>30 23.5 3 3.14159265 0 0</pose>
          <cast_shadows>false</cast_shadows>
          <geometry><plane><normal>0 0 1</normal><size>60 47</size></plane></geometry>
        </visual>""")
        )
    physics.write(world)
    camera = out / "models/OakD-Lite"
    shutil.copytree(Path(os.environ["PX4_GZ_MODELS"]) / "OakD-Lite", camera)
    sdf = camera / "model.sdf"
    tree = ET.parse(sdf)
    link = tree.find("model/link")
    link.remove(link.find("sensor[@type='camera']"))
    depth = link.find("sensor")
    depth.find("camera/image/width").text = "160"
    depth.find("camera/image/height").text = "112"
    depth.find("camera/horizontal_fov").text = "1.83"
    depth.find("update_rate").text = "15"
    if native:
        depth.find("camera/image/height").text = "120"
        depth.find("camera/horizontal_fov").text = str(np.pi / 2)
    if lidar:
        link.append(
            ET.fromstring("""<sensor name="office_scan" type="gpu_lidar">
        <pose>0 0 .08 0 0 0</pose><topic>/office_scan</topic><update_rate>10</update_rate>
        <lidar><scan><horizontal><samples>360</samples><resolution>1</resolution><min_angle>-3.14159265</min_angle><max_angle>3.12413936</max_angle></horizontal>
        <vertical><samples>32</samples><resolution>1</resolution><min_angle>-0.52</min_angle><max_angle>0.78</max_angle></vertical></scan>
        <range><min>0.3</min><max>22</max><resolution>0.01</resolution></range></lidar><always_on>true</always_on></sensor>""")
        )
    tree.write(sdf)
    os.environ["GZ_SIM_RESOURCE_PATH"] = (
        str(camera.parent) + ":" + os.environ["GZ_SIM_RESOURCE_PATH"]
    )
    ns = f"explab_{os.getpid()}"
    os.environ["PX4_UXRCE_DDS_NS"] = ns
    os.environ.pop("PX4_NET_INTERFACE", None)
    import rclpy
    from gz.msgs10.camera_info_pb2 import CameraInfo
    from gz.msgs10.image_pb2 import Image
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node
    from px4_msgs.msg import (
        OffboardControlMode,
        TrajectorySetpoint,
        VehicleOdometry,
        VehicleStatus,
    )
    from rclpy.qos import qos_profile_sensor_data

    sys.path.append(str(root / "px/lib/python3.12/site-packages"))
    from pymavlink import mavutil

    poses = deque(maxlen=100)

    def stamp(m):
        return m.header.stamp.sec * 10**9 + m.header.stamp.nsec

    def pose(m):
        for p in m.pose:
            if p.name == f"x500_depth_{instance}":
                a, b = p.position, p.orientation
                poses.append((stamp(m), [a.x, a.y, a.z], [b.x, b.y, b.z, b.w]))

    data = {}
    gz = Node()
    gz.subscribe(Pose_V, "/world/default/dynamic_pose/info", pose)
    gz.subscribe(Image, "/depth_camera", lambda m: data.update(image=m))
    gz.subscribe(CameraInfo, "/camera_info", lambda m: data.update(info=m))
    if lidar:
        from gz.msgs10.laserscan_pb2 import LaserScan

        gz.subscribe(LaserScan, "/office_scan", lambda m: data.update(lidar=m))
    rclpy.init()
    node = rclpy.create_node(ns)
    prefix = "/" + ns + "/fmu/"
    for key, topic, kind in [
        ("odom", "vehicle_odometry", VehicleOdometry),
        ("status", "vehicle_status_v4", VehicleStatus),
    ]:
        node.create_subscription(
            kind,
            prefix + "out/" + topic,
            lambda m, k=key: data.update({k: m}),
            qos_profile_sensor_data,
        )
    mode = node.create_publisher(
        OffboardControlMode, prefix + "in/offboard_control_mode", 1
    )
    target = node.create_publisher(
        TrajectorySetpoint, prefix + "in/trajectory_setpoint", 1
    )
    with ExitStack() as stack:
        stack.callback(rclpy.shutdown)
        stack.callback(node.destroy_node)

        def run(cmd, name):
            return stack.enter_context(
                process(list(map(str, cmd)), out / (name + ".log"))
            )

        agent = run([root / "dds/bin/MicroXRCEAgent", "udp4", "-p", port], "agent")
        server = run(["gz", "sim", "-s", "-r", "--headless-rendering", world], "gz")
        if gui:
            cfg = out / "live.config"
            template = (root / "jazzy/share/gz/gz-sim8/gui/gui.config").read_text()
            initial = "19 29 9 0 1.19 0" if native else "-0.4 2 7.5 0 1.34 0"
            offset = "-3 0 8" if native else "-1.4 0 6"
            follow = "x: -3 y: 0 z: 9" if native else "x: -1.4 y: 0 z: 6"
            if native == "ARiADNE":
                initial = "19 29 16 0 1.37 0"
                offset = "-2 0 12"
                follow = "x: -2 y: 0 z: 12"
            free_look = ""
            if native == "ARiADNE" or not native:
                free_look = (
                    "gz topic -t /gui/track -m gz.msgs.CameraTrack -p '"
                    f'track_mode: FOLLOW_FREE_LOOK follow_target {{ name: "x500_depth_{instance}" }} '
                    f"follow_offset {{ {follow} }} follow_pgain: 0.3'"
                )
            cfg.write_text(
                template.split('<plugin filename="Shapes"')[0]
                .replace("-6 0 6 0 0.5 0", initial)
                .replace(
                    'name="Camera Tracking">',
                    f'name="Camera Tracking"><follow_offset>{offset}</follow_offset>',
                )
                .replace('show_again="true"', 'show_again="false"')
            )
            run(["gz", "sim", "-g", "--gui-config", cfg.resolve()], "gui")
            run(
                [
                    "bash",
                    "-c",
                    f"""sleep 12
gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 4000 --req 'data: "x500_depth_{instance}"'
gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean --timeout 4000 --req '{follow}'
{free_look}""",
                ],
                "follow",
            )
        time.sleep(3)
        px = run(
            [
                build / "bin/px4",
                "-i",
                instance,
                "-d",
                build / "etc",
                "-w",
                out / "rootfs",
            ],
            "px4",
        )
        gcs = mavutil.mavlink_connection(f"udpout:127.0.0.1:{18570 + int(instance)}")
        stack.callback(gcs.close)

        def commander(*args):
            subprocess.run(
                [build / "bin/px4-commander", "--instance", instance, *args],
                stdout=sys.stderr,
                timeout=2,
                check=True,
            )

        start = time.monotonic()
        beat = last = attempt = 0
        ready = None
        airborne = False
        action = np.zeros(4)
        count = 0
        previous = 0
        while time.monotonic() - start < 100 + steps * 1.2:
            if any(p.poll() is not None for p in [px, server, agent]):
                raise RuntimeError("simulator exited")
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if now - beat > 0.45:
                gcs.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_GCS,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                    0,
                    0,
                    0,
                )
                beat = now
            if len(data) < 4 + int(lidar) or not poses:
                if now - start > 55:
                    raise TimeoutError(
                        (list(data), len(poses), node.get_topic_names_and_types())
                    )
                continue
            od = data["odom"]
            status = data["status"]
            t = poses[-1][0] // 1000
            if t - last < 40000:
                continue
            last = t
            if ready is None:
                ready = t
            off = status.nav_state == status.NAVIGATION_STATE_OFFBOARD
            armed = status.arming_state == status.ARMING_STATE_ARMED
            if airborne and not (armed and off):
                raise RuntimeError("lost SITL offboard mode")
            z = poses[-1][1][2]
            if not airborne:
                action[2] = min(0.65, 1.5 - z)
                airborne = armed and off and abs(z - 1.5) < 0.12
            mode.publish(OffboardControlMode(timestamp=od.timestamp, velocity=True))
            nan = float("nan")
            vx, vy, vz, yaw = map(float, action)
            target.publish(
                TrajectorySetpoint(
                    timestamp=od.timestamp,
                    position=[nan] * 3,
                    velocity=[vy, vx, -vz],
                    acceleration=[nan] * 3,
                    jerk=[nan] * 3,
                    yaw=nan,
                    yawspeed=-yaw,
                )
            )
            if not airborne:
                if t - ready > 3500000 and t - attempt > 1500000:
                    print(
                        "state",
                        t,
                        z,
                        off,
                        armed,
                        status.pre_flight_checks_pass,
                        file=sys.stderr,
                    )
                    if not off:
                        commander("mode", "offboard")
                    elif not armed and status.pre_flight_checks_pass:
                        commander("arm")
                    attempt = t
                if t - ready > 25000000:
                    raise TimeoutError("SITL takeoff")
                continue
            if od.velocity_frame != VehicleOdometry.VELOCITY_FRAME_NED:
                raise ValueError("expected PX4 NED velocity")
            img = data["image"]
            ts = stamp(img)
            if t * 1000 - ts > 250000000:
                raise TimeoutError("stale Gazebo depth")
            if count and ts - previous < 190000000:
                continue
            previous = ts
            pt, p, q = min(list(poses), key=lambda x: abs(x[0] - ts))
            if abs(pt - ts) > 75000000:
                raise ValueError("camera/pose skew")
            info = data["info"]
            if (img.width, img.height, img.step) != (
                info.width,
                info.height,
                4 * img.width,
            ):
                raise ValueError("depth shape")
            u, v = np.meshgrid(
                np.linspace(img.width - 1, 0, 17).round().astype(int),
                np.linspace(img.height - 1, 0, 9).round().astype(int),
            )
            depth = np.frombuffer(img.data, "<f4").reshape(img.height, img.width)[v, u]
            fx, _, cx, _, fy, cy, *_ = info.intrinsics.k
            rays = np.stack([np.ones_like(u), (cx - u) / fx, (cy - v) / fy], -1)
            extra = []
            if native:
                import base64

                if lidar:
                    scan = data["lidar"]
                    st = stamp(scan)
                    pose_scan = min(list(poses), key=lambda x: abs(x[0] - st))
                    if abs(st - pose_scan[0]) > 75000000 or abs(st - ts) > 200000000:
                        raise ValueError("stale lidar")
                    payload = np.asarray(scan.ranges, "<f4")
                    extra = [
                        pose_scan,
                        scan.count,
                        scan.vertical_count,
                        scan.angle_min,
                        scan.angle_step,
                        scan.vertical_angle_min,
                        scan.vertical_angle_step,
                    ]
                else:
                    payload = np.frombuffer(img.data, "<f4")
                extra.append(base64.b64encode(payload).decode())
                if guard:
                    extra = [base64.b64encode(img.data).decode(), extra]
            print(
                json.dumps(
                    [
                        ts,
                        pt,
                        p,
                        q,
                        list(map(float, od.velocity)),
                        rays.reshape(-1, 3).tolist(),
                        np.nan_to_num(depth, nan=-1, posinf=-1, neginf=-1)
                        .flatten()
                        .tolist(),
                        *extra,
                    ]
                )
            )
            if not select.select([sys.stdin], [], [], 2)[0]:
                raise TimeoutError("planner")
            reply = sys.stdin.readline()
            if not reply:
                raise RuntimeError("planner disconnected before episode completion")
            if native and reply.strip() == "null":
                return
            action = np.array(json.loads(reply), float)
            if (
                action.shape != (4,)
                or not np.isfinite(action).all()
                or np.linalg.norm(action[:3]) > 0.81
                or abs(action[3]) > 2
            ):
                raise ValueError("command outside simulation envelope")
            count += 1
            if count == steps + 1:
                return
        raise TimeoutError("SITL episode")


if __name__ == "__main__":
    main(Path(sys.argv[1]).resolve(), sys.argv[2], int(sys.argv[3]))
