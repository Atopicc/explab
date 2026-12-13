"""Rebuild FAEP's stale path cache before cost-matrix construction."""

import sys
from pathlib import Path

source = Path(sys.argv[1]) / "faep_planner/active_perception/src/frontier_finder.cpp"
text = source.read_text()
anchor = "void FrontierFinder::updateFrontierCostMatrix()\n  {"
if "// EXPLAB cache rebuild" not in text:
    if text.count(anchor) != 1:
        raise ValueError("unexpected FAEP source revision")
    source.write_text(
        text.replace(
            anchor,
            anchor
            + """
    // EXPLAB cache rebuild. Never index a tour matrix with stale cluster rows.
    removed_ids_.clear();
    first_new_ftr_ = frontiers_.begin();
    for (auto &cluster : frontiers_) {
      cluster.costs_.clear();
      cluster.paths_.clear();
    }
""",
        )
    )

# FAEP shares FUEL's polynomial fitter and the same collapsed-path case.
manager = (
    Path(sys.argv[1])
    / "faep_planner/exploration_manager/src/fast_exploration_manager.cpp"
)
source = manager.read_text()
anchor = "\n    shortenPath(ed_->path_next_goal_);"
retry = "if (ed_->path_next_goal_.size() < 3) return FAIL;"
if retry not in source:
    assert source.count(anchor) == 1
    manager.write_text(source.replace(anchor, anchor + "\n    " + retry))

# Do not let the command thread outlive its publisher or its trajectory buffer.
folder = Path(sys.argv[1]) / "faep_planner/exploration_manager"
for path, changes in (
    (
        folder / "include/exploration_manager/fast_exploration_fsm.h",
        [
            ("#include <thread>", "#include <thread>\n#include <atomic>"),
            ("bool flightEnd = false;", "std::atomic<bool> flightEnd{false};"),
            (
                "~FastExplorationFSM() {\n  }",
                """~FastExplorationFSM() {
    flightEnd.store(true);
    if (t1.joinable()) t1.join();
  }""",
            ),
        ],
    ),
    (
        folder / "src/fast_exploration_fsm.cpp",
        [
            ("t1.detach();", "// t1 is joined by the FSM destructor."),
            ("while (!flightEnd)", "while (!flightEnd.load() && ros::ok())"),
        ],
    ),
):
    source = path.read_text()
    for old, new in changes:
        if new not in source:
            if source.count(old) != 1:
                raise ValueError(f"unexpected FAEP thread code in {path}: {old}")
            source = source.replace(old, new)
    if source != path.read_text():
        path.write_text(source)

# FAEP samples its trajectory on a 100 Hz thread. The ROS executor must
# read a consistent queue while commands are being popped at the front.
header = folder / "include/exploration_manager/fast_exploration_fsm.h"
impl = folder / "src/fast_exploration_fsm.cpp"
for path, changes in (
    (
        header,
        [
            ("EXPL_STATE state_;", "std::atomic<EXPL_STATE> state_{INIT};"),
            ("int traj_id_;", "int traj_id_ = 0;"),
        ],
    ),
    (
        impl,
        [
            (
                '    if (!receive_traj_)\n      return;\n\n    // cout<<"send cmd order"<<endl;\n    mtx_plan_.lock();',
                """    std::lock_guard<std::mutex> guard(mtx_plan_);
    if (!receive_traj_ || plan_.empty()) return;""",
            ),
            (
                "    mtx_plan_.unlock();\n\n    pos = next_goal.pos;",
                "    // EXPLAB lock_guard owns the command queue.\n    pos = next_goal.pos;",
            ),
            (
                "    displayTrajWithColor(traj_cmd_,",
                "    std::lock_guard<std::mutex> guard(mtx_plan_);\n    displayTrajWithColor(traj_cmd_,",
            ),
            (
                "    R_loop = q.toRotationMatrix();",
                "    std::lock_guard<std::mutex> guard(mtx_plan_);\n    R_loop = q.toRotationMatrix();",
            ),
            (
                "      // mtx_plan_.lock();\n      for (int i = 0; i < plan_.size(); i++)",
                "      std::lock_guard<std::mutex> guard(mtx_plan_);\n      for (int i = 0; i < plan_.size(); i++)",
            ),
            (
                "        // mtx_plan_.lock();\n        state init_state;",
                "        std::lock_guard<std::mutex> guard(mtx_plan_);\n        state init_state;",
            ),
            (
                "        state curState = new_state;",
                "        std::lock_guard<std::mutex> guard(mtx_plan_);\n        state curState = new_state;",
            ),
            (
                "      if (plan_.size() < 100)",
                "      if ([this] { std::lock_guard<std::mutex> lock(mtx_plan_); return plan_.size() < 100; }())",
            ),
            (
                "    k_end_whole = std::max((int)plan_.size() - adaptive_t, 0);",
                """    {
    std::lock_guard<std::mutex> guard(mtx_plan_);
    if (plan_.empty()) return FAIL;
    k_end_whole = std::max((int)plan_.size() - adaptive_t, 0);""",
            ),
            (
                "    A = plan_[plan_.size() - 1 - k_end_whole];",
                "    A = plan_[plan_.size() - 1 - k_end_whole];\n    }",
            ),
            (
                '      ROS_INFO_THROTTLE(1.0, "finish exploration.");',
                '      std::lock_guard<std::mutex> guard(mtx_plan_);\n      ROS_INFO_THROTTLE(1.0, "finish exploration.");',
            ),
        ],
    ),
):
    source = path.read_text()
    for old, new in changes:
        if "k_end_whole = std::max" in old and "// EXPLAB measured restart" in source:
            continue
        if new not in source:
            if source.count(old) != 1:
                raise ValueError(f"unexpected FAEP queue access in {path}: {old}")
            source = source.replace(old, new)
    if source != path.read_text():
        path.write_text(source)

# The original queue assumes an ideal trajectory follower. On simulated hardware
# an interrupted trajectory can leave a persistent hold on the far side of a wall.
source = impl.read_text()
anchor = "    if (plan_.empty()) return FAIL;"
if "// EXPLAB measured restart" not in source:
    if source.count(anchor) != 1:
        raise ValueError("unexpected FAEP planning entry")
    impl.write_text(
        source.replace(
            anchor,
            anchor
            + """
    // EXPLAB measured restart. Keep FAEP's own planner and cost function.
    if (fd_->have_odom_ && (plan_.front().pos - fd_->odom_pos_).norm() > 0.55) {
      state measured;
      measured.pos = fd_->odom_pos_;
      measured.vel = fd_->odom_vel_;
      measured.accel.setZero();
      measured.yaw = fd_->odom_yaw_;
      measured.dyaw = measured.ddyaw = 0.0;
      plan_.assign(1, measured);
      ROS_WARN("EXPLAB FAEP restarting from odometry");
    }""",
        )
    )
