#!/bin/bash
set -eu
cd "$(dirname "$0")/.."
export MAMBA_ROOT_PREFIX="$PWD/.deps/mamba"
exec .deps/bin/micromamba run -p "$PWD/.deps/ros2plan" bash -ec '
export AMENT_PREFIX_PATH="$PWD/.deps/ros2install:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="$PWD/.deps/ros2install/lib:$CONDA_PREFIX/lib:$PWD/.deps/research/glog-prefix/lib:$PWD/.deps/research/TARE-ws/src/tare_planner/or-tools/lib:${LD_LIBRARY_PATH:-}"
export PYTHONPATH="$PWD/scripts:$PWD/.deps/ros2install/lib/python3.12/site-packages:${PYTHONPATH:-}"
exec "$@"' bash "$@"
