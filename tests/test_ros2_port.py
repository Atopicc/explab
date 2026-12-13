import subprocess
import sys

import numpy as np
import pytest

from scripts.check_ros2 import check_libraries, check_targets
from scripts.jazzy_planner import quaternion_from_matrix, quaternion_matrix
from scripts.port_ros2 import convert
from scripts.probe_ros import process


def test_geometry_round_trip():
    for q in ([0, 0, 0, 1], [1, 0, 0, 0], [1, 2, -3, 4], [0, 0, 1, 1]):
        r = quaternion_matrix(q)
        np.testing.assert_allclose(r.T @ r, np.eye(4), atol=1e-12)
        np.testing.assert_allclose(
            quaternion_matrix(quaternion_from_matrix(r)), r, atol=1e-12
        )
    np.testing.assert_allclose(
        quaternion_matrix([0, 0, 1, 1])[:3, 0], [0, 1, 0], atol=1e-12
    )
    with pytest.raises(ValueError, match="quaternion"):
        quaternion_matrix([0, 0, 0, 0])


def test_jazzy_api():
    result = convert("""#include <ros/ros.h>
void cmdCallback() {
  ros::Time start_time_;
  ros::Time heartbeat_time_(0);
  ros::Time start_time, end_time, last_time;
  auto t = ros::Time::now();
  auto dt = ros::Duration(0.02);
  const sensor_msgs::ImageConstPtr &img;
  quadrotor_msgs::PositionCommand cmd;
}""")
    assert "ros::" not in result and "ros/ros.h" not in result
    assert "jazzy::now()" in result and "from_seconds(0.02)" in result
    assert result.count("RCL_ROS_TIME") == 5
    assert "sensor_msgs::msg::Image::ConstSharedPtr" in result
    assert "explab_planners::msg::PositionCommand" in result


def test_ros_dependency_check():
    check_libraries("test", "librclcpp.so libtf2_ros.so")
    for libs in (
        "libroscpp.so",
        "librclcpp.so librostime.so",
        "librclcpp.so not found",
        "libstdc++.so",
        "librclcpp.so /tmp/noetic/lib/foo.so",
    ):
        with pytest.raises(RuntimeError):
            check_libraries("test", libs)


def test_planner_output_check():
    assert check_targets("FAEP", [None] + [[1.0] * 7] * 5) == 5
    for bad in (
        [None] * 20,
        [[0] * 7] * 6,
        [[0, 1, 2, float("nan")]] * 6,
        [["x", 1, 2, 3]] * 6,
    ):
        with pytest.raises(RuntimeError):
            check_targets("EPIC", bad)


def test_abnormal_node_exit(tmp_path):
    with (
        pytest.raises(subprocess.CalledProcessError) as err,
        process(
            [sys.executable, "-c", "raise SystemExit(17)"],
            tmp_path / "failed.log",
            check=True,
        ) as child,
    ):
        child.wait(5)
    assert err.value.returncode == 17


@pytest.mark.parametrize("fsm", ["FastExplorationFSM", "ExplorationFSM"])
def test_spline_visualization_runs_on_executor(fsm):
    code = f"    thread vis_thread(&{fsm}::visualize, this);\n    vis_thread.detach();"
    assert convert(code).strip() == "visualize();"
    assert convert("// " + code) == "// " + code
