"""Patch only extracted build copies for the EXPLAB planner builds."""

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

# EPIC can enter yaw replanning after a recovery segment with no prior yaw curve.
manager = root / "local_planner/minco_planner/src/planner_manager.cpp"
if manager.exists():
    code = manager.read_text()
    anchor = "if (is_static) {\n    yaw_sp = start_yaw;"
    guard = "if (is_static || local_data_.minco_yaw_traj_.getPieceNum() == 0) {\n    yaw_sp = start_yaw;"
    if guard not in code:
        if code.count(anchor) != 1:
            raise ValueError("unexpected EPIC yaw implementation")
        manager.write_text(code.replace(anchor, guard))

# FUEL and FAEP share an SDF mapper. Seed a verified launch volume only when requested.
for source in root.glob("*_planner/plan_env/src/sdf_map.cpp"):
    text = source.read_text()
    anchor = "  // Initialize ROS wrapper"
    if "explab_launch_center" not in text:
        if text.count(anchor) != 1:
            raise ValueError("unexpected SDF source")
        source.write_text(
            text.replace(
                anchor,
                """
      std::vector<double> center;
      if (nh.getParam("explab_launch_center", center) && center.size() == 3) {
        const Eigen::Vector3d p(center[0], center[1], center[2]);
        Eigen::Vector3i lo, hi;
        posToIndex(p - Eigen::Vector3d::Constant(0.49), lo);
        posToIndex(p + Eigen::Vector3d::Constant(0.49), hi);
        for (int x=lo.x(); x<=hi.x(); ++x)
          for (int y=lo.y(); y<=hi.y(); ++y)
            for (int z=lo.z(); z<=hi.z(); ++z) {
              const Eigen::Vector3i cell(x,y,z);
              if (isInMap(cell)) md_->occupancy_buffer_[toAddress(cell)] = mp_->clamp_min_log_;
            }
      }
    """
                + anchor,
            )
        )

# A tracked pose can coincide with an active FALCON grid center. Preserve
# positive off-diagonal costs without accepting negative or NaN path costs.
grid = root / "falcon_planner/exploration_preprocessing/src/hierarchical_grid.cpp"
if grid.exists():
    source = grid.read_text()
    anchor = "cost = getAStarCostYaw(cur_pos, center_free, cur_vel, 0.0, 0.0);"
    floor = "if (cost >= 0.0 && cost <= 1e-4) cost = 1.01e-4;"
    if floor not in source:
        assert anchor in source
        grid.write_text(source.replace(anchor, anchor + "\n        " + floor))

# FUEL can replan from the planned endpoint before PX4 catches up.
# shortenPath collapses a sub-millimetre path to one point. Ask the FSM
# for its normal measured-odometry retry before the polynomial fit.
manager = root / "fuel_planner/exploration_manager/src/fast_exploration_manager.cpp"
if manager.exists():
    source = manager.read_text()
    anchor = "shortenPath(ed_->path_next_goal_);"
    retry = "if (ed_->path_next_goal_.size() < 3) return FAIL;"
    if retry not in source:
        assert anchor in source
        manager.write_text(source.replace(anchor, anchor + "\n  " + retry))

# On simulated tracking lag, start FALCON's next solve from odometry.
fsm = root / "falcon_planner/exploration_manager/src/exploration_fsm.cpp"
if fsm.exists():
    source = fsm.read_text()
    anchor = "fd_->start_yaw_(2) = info->yawdotdot_traj_.evaluateDeBoorT(t_r)[0];"
    recover = """
      if (std::getenv("EXPLAB_FEEDFORWARD") &&
          std::getenv("EXPLAB_FEEDFORWARD")[0] == '1' &&
          (fd_->start_pos_ - fd_->odom_pos_).norm() > 0.35) {
        fd_->start_pos_ = fd_->odom_pos_;
        fd_->start_vel_ = fd_->odom_vel_;
        fd_->start_acc_.setZero();
        fd_->start_yaw_ << fd_->odom_yaw_, 0, 0;
      }"""
    if recover not in source:
        assert source.count(anchor) == 1
        fsm.write_text(
            "#include <cstdlib>\n" + source.replace(anchor, anchor + recover)
        )

# EPIC's GridNode::safe_bubble is a non-owning alias. Free the pool
# allocations exactly once, including bubbles not yet assigned to a node.
bubble = root / "local_planner/path_searching/src/bubble_astar.cpp"
if bubble.exists():
    source = bubble.read_text()
    bad = "delete path_node_pool_[i]->safe_bubble;"
    fix = "delete bubble_node_pool_[i];"
    if fix not in source:
        if source.count(bad) != 1:
            raise ValueError("unexpected EPIC bubble ownership")
        bubble.write_text(source.replace(bad, fix))

# EigenSolver::eigenvectors() returns a temporary. A lazy real() expression
# can outlive it, corrupting the split axis. Keep an unsplittable frontier whole.
for finder in root.glob("*_planner/*/src/frontier_finder.cpp"):
    text = finder.read_text()
    if "bool FrontierFinder::splitHorizontally" not in text:
        continue
    fixed = text.replace(
        "auto values = es.eigenvalues().real();",
        "const Eigen::Vector2d values = es.eigenvalues().real();",
    )
    fixed = fixed.replace(
        "auto vectors = es.eigenvectors().real();",
        "const Eigen::Matrix2d vectors = es.eigenvectors().real();",
    )
    guard = "if (ftr1.cells_.empty() || ftr2.cells_.empty()) return false;"
    if guard not in fixed:
        match = re.search(
            r"(?m)^([ ]+)computeFrontierInfo\(ftr1\);\n\1computeFrontierInfo\(ftr2\);",
            fixed,
        )
        if not match:
            raise ValueError(f"unexpected frontier split in {finder}")
        keep = (
            "frontier.first_pc_ = first_pc;\n" + match[1]
            if "frontier.first_pc_ = first_pc;" in fixed
            else ""
        )
        fixed = (
            fixed[: match.start()]
            + match[1]
            + keep
            + guard
            + "\n"
            + fixed[match.start() :]
        )
    if fixed != text:
        finder.write_text(fixed)
