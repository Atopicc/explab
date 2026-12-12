"""Patch only extracted build copies for the isolated Noetic toolchain."""

import re
import sys
from pathlib import Path

root = Path(sys.argv[1])
for f in root.rglob("CMakeLists.txt"):
    if f.is_symlink():
        continue
    s = f.read_text()
    s = (
        s.replace("/usr/local/lib/libnlopt.so", "$ENV{CONDA_PREFIX}/lib/libnlopt.so")
        .replace("/usr/local/include", "$ENV{CONDA_PREFIX}/include")
        .replace(
            "/usr/lib/x86_64-linux-gnu/libglfw.so", "$ENV{CONDA_PREFIX}/lib/libglfw.so"
        )
    )
    s = re.sub(r"-std=c\+\+(11|14)", "-std=c++17", s)
    s = s.replace("CMAKE_CXX_STANDARD 14", "CMAKE_CXX_STANDARD 17").replace(
        "-O3", "-O1"
    )
    if s != f.read_text():
        f.write_text(s)
for f in root.rglob("uav_utils/CMakeLists.txt"):
    s = f.read_text()
    if "if(CATKIN_ENABLE_TESTING)" not in s:
        f.write_text(
            s.replace(
                "catkin_add_gtest(", "if(CATKIN_ENABLE_TESTING)\ncatkin_add_gtest("
            )
            + "\nendif()\n"
        )
for f in root.rglob("map_publisher.cpp"):
    s = f.read_text().replace("pcl/io/io.h", "pcl/common/io.h")
    if s != f.read_text():
        f.write_text(s)
for f in root.rglob("geo_utils.hpp"):
    s = f.read_text()
    new = s.replace(
        "const Eigen::Vector3d &r)\n        {",
        "const Eigen::Vector3d &r) const\n        {",
    )
    if new != s:
        f.write_text(new)
for f in root.rglob("odom_visualization/package.xml"):
    s = f.read_text()
    if "quadrotor_msgs" not in s:
        f.write_text(
            s.replace(
                "</package>", "<build_depend>quadrotor_msgs</build_depend>\n</package>"
            )
        )
f = root / "global_planner/exploration_manager/CMakeLists.txt"
if (
    f.exists()
    and "target_link_libraries(exploration_node ${PCL_LIBRARIES})" not in f.read_text()
):
    with f.open("a") as out:
        out.write("\ntarget_link_libraries(exploration_node ${PCL_LIBRARIES})\n")
# ROS Noetic EPIC starts RViz unconditionally. Omit just the viewer.
f = root / "global_planner/exploration_manager/launch/simulation_garage.launch"
if f.exists():
    s = f.read_text()
    updated = re.sub(
        r'<include file="\$\(find epic_planner\)/launch/rviz.launch">\s*</include>',
        "",
        s,
    )
    if updated != s:
        f.write_text(updated)
# Destroy timer handles before the ROS global timer manager, and disconnect
# EPIC's synchronizer before its subscribers are destroyed.
for f in [
    root / "uav_simulator/local_sensing/src/depth_render_node.cpp",
    root / "MARSIM/local_sensing/src/opengl_render_node.cpp",
]:
    if not f.exists():
        continue
    s = f.read_text()
    match = re.search(r"^ros::Timer local_sensing_timer, [^;]+;", s, re.MULTILINE)
    if match:
        s = s.replace(match[0], "", 1).replace(
            "  local_sensing_timer = nh.createTimer",
            "  " + match[0] + "\n  local_sensing_timer = nh.createTimer",
        )
        f.write_text(s)
for f in root.glob("global_planner/exploration_manager/include/*/*fsm*"):
    s = f.read_text()
    if "~FastExplorationFSM() {}" in s:
        f.write_text(
            s.replace(
                "~FastExplorationFSM() {}",
                "~FastExplorationFSM() { sync_cloud_odom_.reset(); }",
            )
        )
