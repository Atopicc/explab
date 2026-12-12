#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/.."
case "$1" in TARE|FALCON) ;; *) exit 2;; esac
.deps/bin/micromamba run -p "$PWD/.deps/noetic" bash -ec '
base="$PWD/.deps/research"
source "$base/$1-ws/devel/setup.bash"
export LD_LIBRARY_PATH="$base/glog-prefix/lib:$base/TARE-ws/src/tare_planner/or-tools/lib:$LD_LIBRARY_PATH"
export PYTHONPATH="$PWD/shared:$PWD/framework:$PYTHONPATH"
exec python scripts/research_ros.py "$@"
' bash "$@"
.cpu/bin/python -m examples.research_score "$2"
