#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
scripts/prepare_ros.sh ros2plan
if (($#==0)); then set -- TARE FUEL FAEP FALCON EPIC; fi
for planner in "$@"; do
 case "$planner" in
 TARE|FAEP|FALCON) EXPLAB_SOURCE_ONLY=1 scripts/build_research.sh "$planner" ;;
 FUEL|EPIC) EXPLAB_SOURCE_ONLY=1 scripts/build_paper.sh "$planner" ;;
 *) exit 2 ;;
 esac
done
python3 scripts/port_ros2.py "$@"
scripts/ros2_env.sh cmake -S integrations/ros2 -B .deps/ros2build -GNinja -DCMAKE_AR=$PWD/.deps/ros2plan/bin/x86_64-conda-linux-gnu-ar -DCMAKE_RANLIB=$PWD/.deps/ros2plan/bin/x86_64-conda-linux-gnu-ranlib -DCMAKE_INSTALL_PREFIX=$PWD/.deps/ros2install -DCMAKE_POLICY_VERSION_MINIMUM=3.5
scripts/ros2_env.sh ninja -C .deps/ros2build -j${JOBS:-3} -k 0 install
