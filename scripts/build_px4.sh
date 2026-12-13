#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/.."
root=$PWD/.deps
src=$root/PX4-Autopilot
[[ -d $src ]] || git clone --depth=1 --branch v1.18.0 https://github.com/PX4/PX4-Autopilot.git "$src"
test "$(git -C "$src" rev-parse HEAD)" = 935addf1d6bec6e955b155494a52e7eb4b750eb3
if ! test -x "$root/px/bin/python"; then .cpu/bin/python -m venv "$root/px"; fi
if ! test -f "$root/px/installed"; then
 "$root/px/bin/python" -m pip install -c docs/px4.lock -r "$src/Tools/setup/requirements.txt"
 "$root/px/bin/python" -m pip freeze > runs/framework/px4.freeze
 touch "$root/px/installed"
fi
mkdir -p "$root/px-tools"
for name in ar ld ranlib nm objcopy objdump strip size; do ln -sfn "$root/ros2plan/bin/x86_64-conda-linux-gnu-$name" "$root/px-tools/$name"; done
export PATH="$root/px-tools:$root/px/bin:$root/ros2plan/bin:$PATH"
export CMAKE_PREFIX_PATH="$root/jazzy"
export PKG_CONFIG_PATH="$root/jazzy/lib/pkgconfig"
export CC="$root/ros2plan/bin/gcc" CXX="$root/ros2plan/bin/g++"
cd "$src"
git submodule update --init --recursive --depth 1 --jobs 4 Tools/simulation/gz src/lib/events/libevents src/modules/mavlink/mavlink src/modules/uxrce_dds_client/Micro-XRCE-DDS-Client src/drivers/gps/devices src/modules/simulation/gz_plugins/optical_flow/PX4-OpticalFlow
cmake --fresh -S . -B build/px4_sitl_default -G Ninja -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DCMAKE_AR="$root/ros2plan/bin/gcc-ar" -DCMAKE_RANLIB="$root/ros2plan/bin/gcc-ranlib" -DCONFIG=px4_sitl_default -DPYTHON_EXECUTABLE="$root/px/bin/python"
# EXPLAB uses Gazebo built-ins. The optional PX4 optical-flow plugin requires OpenCV 4.
cmake --build build/px4_sitl_default --target px4 --parallel 3
