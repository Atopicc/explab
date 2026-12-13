"""Launch generated native ROS 2 nodes from the pinned indoor configuration."""

import hashlib
import json
import os
import re
import shutil
import threading
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

if __package__:
    from .probe_ros import process
else:
    from probe_ros import process


def quaternion_matrix(q):
    norm = np.linalg.norm(q)
    if not np.isfinite(norm) or norm == 0:
        raise ValueError("invalid quaternion")
    x, y, z, w = np.asarray(q) / norm
    s = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    m = np.eye(4)
    m[:3, :3] += 2 * (w * s + s @ s)
    return m


def quaternion_from_matrix(m):
    r = m[:3, :3]
    # Davenport's symmetric eigenproblem in xyzw order.
    t = np.trace(r)
    k = np.empty((4, 4))
    k[:3, :3] = r + r.T - np.eye(3) * t
    k[3, 3] = t
    k[:3, 3] = k[3, :3] = [r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]]
    return np.linalg.eigh(k)[1][:, -1]


def configurations(ws, xml, out, overrides=None):
    import yaml

    packages = {
        ET.parse(f).findtext("name"): f.parent
        for f in (ws / "src").rglob("package.xml")
    }
    params = {}
    nodes = {}

    def parse(element, args, ns=""):
        def expand(value):
            speed = re.fullmatch(
                r"\$\(eval 1\.0 \* arg\('(max_acc|max_vel)'\)\)", value
            )
            if speed:
                return args[speed[1]]
            angle = re.fullmatch(r"\$\(eval (\d+) \* 3\.1415926 / 180\.0\)", value)
            if angle:
                return str(float(angle[1]) * 3.1415926 / 180)
            if "$(eval" in value:
                raise ValueError(value)
            value = re.sub(r"\$\(arg (.*?)\)", lambda m: args[m[1]], value)
            return re.sub(r"\$\(find (.*?)\)", lambda m: str(packages[m[1]]), value)

        for child in element:
            tag = child.tag
            if tag == "arg":
                if "value" in child.attrib or child.get("name") not in args:
                    args[child.get("name")] = expand(
                        child.get("value", child.get("default", ""))
                    )
            elif tag == "include":
                passed = {
                    a.get("name"): expand(a.get("value")) for a in child.findall("arg")
                }
                parse(ET.parse(expand(child.get("file"))).getroot(), passed)
            elif tag == "node":
                name = child.get("name")
                if name == "waypoint_generator":
                    continue
                nodes[name] = []
                parse(child, args.copy(), name)
            elif tag == "remap":
                nodes[ns].append(
                    expand(child.get("from")) + ":=" + expand(child.get("to"))
                )
            elif tag in ("param", "rosparam"):

                def put(key, v, ns=ns):
                    if isinstance(v, dict):
                        for sub, item in v.items():
                            put("/".join(filter(None, [key, sub])), item, ns)
                    else:
                        path = key if key.startswith("/") else ns + "/" + key
                        if (
                            isinstance(v, list)
                            and v
                            and all(type(i) in (int, float) for i in v)
                        ):
                            v = list(map(float, v))
                        if v is not None and v != []:
                            params[path.strip("/")] = v

                if tag == "param":
                    value = expand(child.get("value"))
                    val = {"string": str, "str": str, "double": float, "int": int}.get(
                        child.get("type"), yaml.safe_load
                    )(value)
                    put(child.get("name"), val)
                elif child.get("file"):
                    put("", yaml.safe_load(Path(expand(child.get("file"))).read_text()))
                else:
                    put(child.get("param", ""), yaml.safe_load(child.text))
            else:
                raise ValueError(ET.tostring(child))

    parse(ET.parse(xml).getroot(), {})
    for name, remaps in nodes.items():
        values = {}
        for key, val in params.items():
            first, _, rest = key.partition("/")
            if first in nodes and first != name:
                continue
            if first == name:
                key = rest
            if key == "exploration/tsp_dir":
                shutil.copytree(val, out / "resource", dirs_exist_ok=True)
                val = str(out / "resource")
            values[key.replace("/", ".")] = val
        if name == "traj_server" and "exploration_node/odometry_topic" in params:
            values["odometry_topic"] = params["exploration_node/odometry_topic"]
        if overrides and name != "traj_server":
            from office_sensors import settings

            settings(values, overrides)
        path = out / (name + ".yaml")
        path.write_text(yaml.safe_dump({"/**": {"ros__parameters": values}}))
        yield name, path, remaps


def start(stack, name, ws, out, xml):
    os.environ.update(
        RMW_IMPLEMENTATION=os.environ.get("EXPLAB_PLANNER_RMW", "rmw_cyclonedds_cpp"),
        ROS_DOMAIN_ID=str(90 + int(os.getenv("EXPLAB_INSTANCE", "7"))),
        ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
        ROS_LOG_DIR=str(out / "log"),
        EXPLAB_RUN=str(out),
        OMP_NUM_THREADS="2",
        OPENBLAS_NUM_THREADS="1",
        RCUTILS_LOGGING_BUFFERED_STREAM="0",
    )
    (out / "log").mkdir()
    (out / "resource").mkdir()
    import rclpy

    rclpy.init()
    node = rclpy.create_node("explab_sitl")
    stop = threading.Event()

    def spin():
        while not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.05)

    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    stack.callback(rclpy.shutdown)
    stack.callback(node.destroy_node)
    stack.callback(thread.join)
    stack.callback(stop.set)
    children = []
    profile = Path(os.getenv("EXPLAB_PROFILE", "config/office.json"))
    overrides = json.loads(profile.read_text())[name]
    (out / "profile.json").write_text(
        json.dumps({name: overrides}, indent=2, allow_nan=False)
    )
    for nm, config, remaps in configurations(ws, xml, out, overrides):
        planner = nm != "traj_server"
        exe = Path(".deps/ros2install/lib/explab_planners").resolve() / (
            name + ("_node" if planner else "_traj")
        )
        args = [
            str(exe),
            "--ros-args",
            "-r",
            "__node:=" + nm,
            "--params-file",
            str(config),
        ]
        for rule in remaps:
            args.extend(["-r", rule])
        children.append(
            stack.enter_context(
                process(
                    args,
                    out / ("launch.log" if planner else "traj.log"),
                    cwd=out,
                    check=True,
                )
            )
        )
    return node, children


def record_nodes(out, children):
    """Record what each process actually loaded, including dynamic RMW plugins."""
    nodes = []
    for child in children:
        root = Path("/proc") / str(child.pid)
        paths = sorted(
            {
                line.split()[-1]
                for line in (root / "maps").read_text().splitlines()
                if "/" in line and ".so" in line
            }
        )
        exe = root / "exe"
        name = Path(child.args[0]).name
        (out / f"{name}.maps").write_text("\n".join(paths) + "\n")
        if not any("/librclcpp.so" in p for p in paths) or any(
            token in p
            for token in ("/libroscpp", "/librosconsole", "/librostime", "/noetic/")
            for p in paths
        ):
            raise RuntimeError(f"{name}: unexpected ROS libraries")
        nodes.append(
            {
                "executable": name,
                "sha256": hashlib.sha256(exe.read_bytes()).hexdigest(),
                "rmw": [
                    Path(p).name
                    for p in paths
                    if "/librmw_" in p and p.endswith("_cpp.so") and "__" not in p
                ],
            }
        )
    (out / "nodes.json").write_text(
        json.dumps(
            {
                "distro": os.environ["ROS_DISTRO"],
                "domain": int(os.environ["ROS_DOMAIN_ID"]),
                "nodes": nodes,
            },
            indent=2,
        )
        + "\n"
    )
