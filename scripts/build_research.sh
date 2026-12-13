#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/.."
base=$PWD/.deps/research
mkdir -p "$base"
fetch(){
 local dest=$base/${1##*/}
 if [[ ! -d $dest/.git ]]; then
  git init -q "$dest"
  git -C "$dest" fetch --depth 1 "https://github.com/$1.git" "$2"
  git -C "$dest" checkout -q --detach FETCH_HEAD
 fi
 test "$(git -C "$dest" rev-parse HEAD)" = "$2"
}
planner_toolchain(){
 if [[ ${EXPLAB_SOURCE_ONLY:-0} == 1 ]]; then
  scripts/ros2_env.sh "$@"
 else
  .deps/bin/micromamba run -p "$PWD/.deps/noetic" "$@"
 fi
}
ws=$base/$1-ws
case "$1" in
 ARiADNE)
 fetch marmotlab/ARiADNE ea8bc6adb967dff29438dae3df089f4ec9b42920
 fetch marmotlab/ARiADNE-ROS-Planner 773ebcf60334b2a16a865f1207938f53fee92031
 mkdir -p "$base/ariadne-local"
 cp "$base/ARiADNE/"*.py "$base/ariadne-local/"
 ln -sfn "$base/ARiADNE/maps" "$base/ariadne-local/maps"
 sed -i "s/robot_belief.itemset((y, x), k)/robot_belief[y, x] = k/" "$base/ariadne-local/sensor.py"
 sed -i "s/np.lib.pad/np.pad/g" "$base/ariadne-local/utils.py"
 .rl/bin/python -m pip install scikit-image==0.26.0
 exit ;;
 FAEP)
 fetch Zyhlibrary/FAEP 5a59d0a04b527e2e93d0ac8c00111c74d6da288f
 test -d .deps/FUEL-ws/src/uav_simulator || scripts/build_paper.sh FUEL
 mkdir -p "$ws/src"
 test -d "$ws/src/faep_planner" || cp -a "$base/FAEP/faep_planner" "$ws/src/"
 test -d "$ws/src/uav_simulator" || cp -a .deps/FUEL-ws/src/uav_simulator "$ws/src/"
 python3 scripts/paper_compat.py "$ws/src"
 sed -i "/^  nlopt$/d" "$ws/src/faep_planner/bspline_opt/CMakeLists.txt"
 sed -i 's@# /usr/lib/x86_64-linux-gnu/libnlopt.so@$ENV{CONDA_PREFIX}/lib/libnlopt.so@' "$ws/src/faep_planner/bspline_opt/CMakeLists.txt"
 sed -i '/^add_executable(write_tsp/,$d' "$ws/src/faep_planner/exploration_manager/CMakeLists.txt"
 sed -i 's@/home/zyh/zyh/code/[^/]*/@@g' "$ws/src/faep_planner/"*/src/*.cpp
 sed -i "s/-ldw//g" "$ws/src/faep_planner/plan_manage/CMakeLists.txt"
 python3 scripts/faep_compat.py "$ws/src"
 targets="" ;;
 TARE)
 fetch caochao39/tare_planner 44500592b86138257273e0cab264e6a847ccefc7
 mkdir -p "$ws/src"
 test -d "$ws/src/tare_planner" || cp -a "$base/tare_planner/src/tare_planner" "$ws/src/"
 f="$ws/src/tare_planner/src/keypose_graph/keypose_graph.cpp"
 grep -q "#include <stack>" "$f" || sed -i "1i#include <stack>" "$f"
 # Sample only from the remaining candidates after erase and re-ranking.
 f="$ws/src/tare_planner/src/local_coverage_planner/local_coverage_planner.cpp"
 sed -i '/Randomly select the next point/,/queue_idx = gen_next_queue_idx(gen);/{s/queue\.size()/queue_copy.size()/g;s/queue\[i\]/queue_copy[i]/g;}' "$f"
 targets=tare_planner ;;
 FALCON)
 fetch HKUST-Aerial-Robotics/FALCON 312eb4d32c6c7af1a482f94a0a204aa2bb150cca
 fetch google/glog b33e3bad4c46c8a6345525fd822af355e5ef9446
 if [[ ${EXPLAB_SOURCE_ONLY:-0} != 1 || ! -e "$base/glog-prefix/lib/libglog.so" ]]; then
 glog_build="$base/glog-ninja-build"
 if [[ ${EXPLAB_SOURCE_ONLY:-0} == 1 ]]; then glog_build="$base/glog-jazzy-build"; fi
 planner_toolchain cmake -S "$base/glog" -B "$glog_build" -G Ninja -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DCMAKE_INSTALL_PREFIX="$base/glog-prefix" -DWITH_GFLAGS=OFF -DBUILD_TESTING=OFF -DWITH_UNWIND=OFF
 planner_toolchain cmake --build "$glog_build" -j2 --target install
 fi
 mkdir -p "$ws/src"
 for pkg in falcon_planner uav_simulator/utils/quadrotor_msgs uav_simulator/poscmd_2_odom; do
 test -d "$ws/src/${pkg##*/}" || cp -a "$base/FALCON/$pkg" "$ws/src/"
 done
 fetch ros/geometry f23e0aa39053a57263615ebb7d603fc97f09707c
 test -d "$ws/src/eigen_conversions" || cp -a "$base/geometry/eigen_conversions" "$ws/src/"
 grep -q "<build_depend>eigen_conversions" "$ws/src/falcon_planner/exploration_utils/package.xml" || sed -i "/^<.package>$/i <build_depend>eigen_conversions</build_depend>" "$ws/src/falcon_planner/exploration_utils/package.xml"
 cp "$base/geometry/tf_conversions/src/tf_eigen.cpp" "$ws/src/eigen_conversions/src/"
 cp -r "$base/geometry/tf_conversions/include/tf_conversions" "$ws/src/eigen_conversions/include/"
 grep -q tf_eigen.cpp "$ws/src/eigen_conversions/CMakeLists.txt" || sed -i "/eigen_msg.cpp/a src/tf_eigen.cpp" "$ws/src/eigen_conversions/CMakeLists.txt"
 python3 scripts/paper_compat.py "$ws/src"
 find "$ws/src" -name CMakeLists.txt -exec sed -i 's/-ldw//g' {} +
 sed -i 's/^#define BACKWARD_HAS_DW 1/#define BACKWARD_HAS_DW 0/' "$ws"/src/falcon_planner/exploration_utils/include/backward/backward.hpp
 f="$ws/src/falcon_planner/voxel_mapping/include/voxel_mapping/tsdf.h"
 grep -q "#include <mutex>" "$f" || sed -i "1i#include <mutex>" "$f"
 # Restore the upstream solver budget on older cached workspaces.
 solver=falcon_planner/exploration_utils/src/sop_solver/solver.cpp
 sed -i 's/elapsed_time.count() > 0.2 \* time_limit)/elapsed_time.count() > time_limit)/' "$ws/src/$solver"
 cmp "$base/FALCON/$solver" "$ws/src/$solver"
 targets="quadrotor_msgs exploration_manager poscmd_2_odom" ;;
 *) exit 2 ;;
esac
if [[ ${EXPLAB_SOURCE_ONLY:-0} == 1 ]]; then exit 0; fi
planner_toolchain bash -ec '
cd "$1"
export CPLUS_INCLUDE_PATH="$1/devel/include:$1/src/eigen_conversions/include:$2/glog-prefix/include:$CONDA_PREFIX/include/eigen3:$CONDA_PREFIX/include"
export LIBRARY_PATH="$2/glog-prefix/lib:$CONDA_PREFIX/lib"
python -c "import em;assert hasattr(em, \"RAW_OPT\")" || python -m pip install --no-deps --force-reinstall empy==3.3.4
if [[ -z "$3" ]]; then catkin config --skiplist rviz_plugins multi_map_server; fi
catkin config --extend "$CONDA_PREFIX" --cmake-args -DCMAKE_EXE_LINKER_FLAGS="-Wl,-rpath-link,$1/devel/lib,-rpath-link,$2/glog-prefix/lib" -DCATKIN_ENABLE_TESTING=OFF -DCMAKE_CXX_STANDARD=17 -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DCMAKE_POLICY_DEFAULT_CMP0167=OLD -DPYTHON_EXECUTABLE="$CONDA_PREFIX/bin/python" -DCMAKE_AR="$CONDA_PREFIX/bin/x86_64-conda-linux-gnu-ar" -DCMAKE_RANLIB="$CONDA_PREFIX/bin/x86_64-conda-linux-gnu-ranlib" -DCMAKE_C_FLAGS=-fcommon -UCMAKE_PREFIX_PATH
catkin build $3 --no-status --no-notify --summarize --continue-on-failure -j2 -p1
' bash "$ws" "$base" "$targets"
