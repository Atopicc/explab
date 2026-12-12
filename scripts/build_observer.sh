#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.deps"
mkdir -p observer/msg
cp PX4-Autopilot/msg/versioned/{VehicleOdometry,VehicleStatus,TrajectorySetpoint}.msg observer/msg/
cp PX4-Autopilot/msg/OffboardControlMode.msg observer/msg/
cat > observer/package.xml <<'XML'
<package format="3">
<name>px4_msgs</name><version>1.18.0</version>
<description>EXPLAB simulation subset</description>
<maintainer email="dev@example.org">EXPLAB</maintainer>
<license>BSD-3-Clause</license>
<buildtool_depend>ament_cmake</buildtool_depend>
<buildtool_depend>rosidl_default_generators</buildtool_depend>
<exec_depend>rosidl_default_runtime</exec_depend>
<member_of_group>rosidl_interface_packages</member_of_group>
<export><build_type>ament_cmake</build_type></export>
</package>
XML
cat > observer/CMakeLists.txt <<'CMAKE'
cmake_minimum_required(VERSION 3.16)
project(px4_msgs)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(px4_msgs "msg/VehicleOdometry.msg" "msg/VehicleStatus.msg" "msg/TrajectorySetpoint.msg" "msg/OffboardControlMode.msg")
ament_export_dependencies(rosidl_default_runtime)
ament_package()
CMAKE
bin/micromamba run -p "$PWD/jazzy" bash -ec '
export PATH="$PWD/px-tools:$PATH:$PWD/noetic/bin"
export CC=$PWD/noetic/bin/gcc CXX=$PWD/noetic/bin/g++
"$PWD/noetic/bin/cmake" -S observer -B observer-build -G Ninja -DCMAKE_INSTALL_PREFIX=$PWD/messages -DPython3_EXECUTABLE=$PWD/jazzy/bin/python -DBUILD_TESTING=OFF
"$PWD/noetic/bin/cmake" --build observer-build -j3
"$PWD/noetic/bin/cmake" --install observer-build'
