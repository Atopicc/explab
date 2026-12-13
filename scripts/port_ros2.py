"""Materialize the pinned planner sources in the Jazzy build tree."""

import re
import sys
from pathlib import Path


def convert(text):
    # FALCON and FUEL render the active spline. A detached renderer can
    # read partially replaced knots or run after the FSM has been destroyed.
    # Keep marker publication on the node's single-threaded executor.
    text = re.sub(
        r"^([ \t]*)thread vis_thread\(&(?:Fast)?ExplorationFSM::visualize, this\);\s*vis_thread\.detach\(\);",
        r"\1visualize();",
        text,
        flags=re.MULTILINE,
    )
    text = re.sub(
        r'^\s*#include\s*[<"](?:ros|tf|pcl_ros|std_msgs|nav_msgs|geometry_msgs|sensor_msgs|visualization_msgs|quadrotor_msgs)/[^>"]+[>"]',
        '#include "adapter.hpp"',
        text,
        flags=re.MULTILINE,
    )
    text = re.sub(
        r'^\s*#include\s*[<"](?:trajectory/Bspline|bspline/Bspline|traj_utils/PolyTraj)\.h[>"]',
        '#include "adapter.hpp"',
        text,
        flags=re.MULTILINE,
    )
    text = text.replace("cv_bridge/cv_bridge.h", "cv_bridge/cv_bridge.hpp")
    text = re.sub(
        r"\b(?:quadrotor_msgs|bspline|traj_utils|trajectory)::(PositionCommand|Bspline|PolyTraj|TakeoffLand)",
        r"explab_planners::\1",
        text,
    )
    text = re.sub(r"\b(\w+_msgs|explab_planners)::([A-Z]\w*)", r"\1::msg::\2", text)
    text = re.sub(
        r"(::msg::\w+?)(?:::)?(ConstPtr|Ptr)\b",
        lambda m: m[1] + ("::SharedPtr" if m[2] == "Ptr" else "::ConstSharedPtr"),
        text,
    )
    text = re.sub(r"\bros::", "jazzy::", text)
    text = (
        text.replace("jazzy::Time::now()", "jazzy::now()")
        .replace(".toSec()", ".seconds()")
        .replace(".toNSec()", ".nanoseconds()")
    )
    text = re.sub(
        r"jazzy::Duration\(([^()]*)\)\.sleep\(\)",
        r"rclcpp::sleep_for(std::chrono::nanoseconds(int64_t(1e9*(\1))))",
        text,
    )
    text = text.replace("jazzy::Duration(", "jazzy::Duration::from_seconds(")
    text = text.replace("tf::quaternionMsgToTF", "tf2::fromMsg")
    text = re.sub(r"\btf::", "tf2::", text)
    text = re.sub(
        r"(message_filters::Subscriber<[^>]+>\()\s*(?:nh|node_),\s*([^,]+),\s*(\d+)\)",
        r"\1jazzy::node, \2, rclcpp::QoS(\3).get_rmw_qos_profile())",
        text,
    )
    text = re.sub(
        r"(\w+(?:->|\.)header\.stamp)\.seconds\(\)", r"jazzy::Time(\1).seconds()", text
    )
    text = re.sub(r"(\w+)\.isZero\(\)", r"(\1.nanoseconds()==0)", text)
    text = text.replace(".getTopic().c_str()", "->get_topic_name()")
    text = text.replace("std_srvs/Empty.h", "std_srvs/srv/empty.hpp").replace(
        "std_srvs::Empty", "std_srvs::srv::Empty"
    )
    text = text.replace(
        'jazzy::package::getPath("exploration_manager")',
        'std::string(std::getenv("EXPLAB_RUN"))',
    ).replace(
        'jazzy::package::getPath("exploration_utils")',
        'std::string(std::getenv("EXPLAB_RUN"))',
    )
    text = text.replace("jazzy::Time(0)", "jazzy::Time(0,0,RCL_ROS_TIME)")
    text = text.replace("marker_sub_.shutdown();", "marker_sub_.reset();").replace(
        "tpass += (e.current_real - e.last_real).seconds();",
        "static auto last=jazzy::now(); auto now=jazzy::now(); tpass += (now-last).seconds(); last=now;",
    )
    text = re.sub(
        r"pgTVioCallback\(geometry_msgs::msg::Pose msg\)(\s*\{)?",
        lambda m: (
            "pgTVioCallback(geometry_msgs::msg::Pose::ConstSharedPtr incoming)"
            + ("{ auto msg=*incoming;" if m[1] else "")
        ),
        text,
    )
    text = re.sub(
        r"#include <kindr/minkindr_conversions/kindr_(tf|xml|msg).h>",
        '#include "transform.hpp"',
        text,
    )
    text = text.replace(
        "it->header.stamp < timestamp", "jazzy::Time(it->header.stamp) < timestamp"
    ).replace(
        "it->header.stamp - timestamp", "jazzy::Time(it->header.stamp) - timestamp"
    )
    if "std_msgs::msg::Float64" in text:
        text = "#include <std_msgs/msg/float64.hpp>\n" + text
    text = (
        text.replace("Eigen::MatrixBase<Matrix##SUFFIX>::ConstantReturnType", "auto")
        .replace(
            "jazzy::Duration timestamp_tolerance_;",
            "jazzy::Duration timestamp_tolerance_{0,0};",
        )
        .replace("Duration::from_seconds()", "Duration::from_seconds(0.0)")
    )
    text = text.replace(
        "queue.front()->header.stamp.seconds()",
        "jazzy::Time(queue.front()->header.stamp).seconds()",
    )
    if "cmdCallback" in text:
        text = (
            text.replace(
                "jazzy::Time start_time_;", "jazzy::Time start_time_{0,0,RCL_ROS_TIME};"
            )
            .replace(
                "jazzy::Time heartbeat_time_(0);",
                "jazzy::Time heartbeat_time_(0,0,RCL_ROS_TIME);",
            )
            .replace(
                "flight_start_time, flight_end_time, last_time;",
                "flight_start_time{0,0,RCL_ROS_TIME}, flight_end_time{0,0,RCL_ROS_TIME}, last_time{0,0,RCL_ROS_TIME};",
            )
        )
    text = text.replace(
        "jazzy::Time start_time, end_time, last_time;",
        "jazzy::Time start_time{0,0,RCL_ROS_TIME}, end_time{0,0,RCL_ROS_TIME}, last_time{0,0,RCL_ROS_TIME};",
    )
    if "minco_traj_" in text:
        text = text.replace(
            "jazzy::Time start_time_;", "jazzy::Time start_time_{0,0,RCL_ROS_TIME};"
        )
    return text


def write(path, text):
    if path.exists() and path.read_text() == text:
        return
    path.parent.mkdir(exist_ok=True, parents=True)
    path.write_text(text)


def port(n):
    root = Path(".deps").resolve()
    src = (
        root
        / ("research" if n in ["TARE", "FAEP", "FALCON"] else "")
        / (n + "-ws")
        / "src"
    )
    out = root / "ros2build/src" / n
    lines = Path("integrations/ros2", n + ".txt").read_text().splitlines()
    files = []
    paths = []
    extra = []
    traj = ""
    for line in lines:
        if "*" in line:
            files.extend(
                p for p in sorted(src.glob(line)) if p.stem.lower() not in ["main"]
            )
        elif (src / line).is_dir():
            if "or-tools" in line:
                paths.append(src / line)
                extra.append(src / "tare_planner/or-tools/lib/libortools.so")
                continue
            paths.append(out / line)
            for h in (src / line).rglob("*"):
                if h.is_file() and h.suffix in [
                    ".h",
                    ".hpp",
                    ".inl",
                    ".tpp",
                    ".hh",
                    "",
                ]:
                    write(
                        out / h.relative_to(src), convert(h.read_text(errors="replace"))
                    )
        else:
            p = out / line
            content = convert((src / line).read_text())
            if p.name.endswith("exploration_manager.cpp"):
                # LKH.h defines global C data. Only link its owning translation unit.
                content = re.sub(
                    r'#include [<"]lkh_tsp_solver/lkh_interface.h[>"]',
                    "int solveTSPLKH(const char*);",
                    content,
                )
            write(p, content)
            if p.stem in ["tare_planner_node", "exploration_node"]:
                main = p
            elif p.stem == "traj_server":
                traj = p
            else:
                files.append(p)
    if n == "FALCON":
        paths.append(root / "research/glog-prefix/include")
        extra.append(root / "research/glog-prefix/lib/libglog.so")
    if n == "EPIC":
        extra.extend(["qhull_r", "tbb"])
    write(
        out / "sources.cmake",
        "".join(
            "set(" + k + " " + " ".join(map(str, v)) + ")\n"
            for k, v in {
                "paths": paths,
                "sources": files,
                "extra": extra,
                "main": [main],
                "traj": [traj],
            }.items()
        ),
    )


if __name__ == "__main__":
    for planner in sys.argv[1:] or ["TARE", "FUEL", "FAEP", "FALCON", "EPIC"]:
        port(planner)
