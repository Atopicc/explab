#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/.."
case "$1" in FUEL|TARE|FALCON|FAEP|EPIC) ;; *) exit 2 ;; esac
case ${EXPLAB_ROS:-2} in 1|2) ;; *) echo "EXPLAB_ROS must be 1 or 2" >&2; exit 2 ;; esac
if [[ ${EXPLAB_ROS:-2} == 2 ]]; then
 export EXPLAB_ROS=2 PYTHONPATH="$PWD/shared:$PWD/framework:${PYTHONPATH:-}"
 case "$1" in FUEL|EPIC) base=$PWD/.deps ;; *) base=$PWD/.deps/research ;; esac
 exec scripts/ros2_env.sh python -u scripts/native_planner.py "$@" "$base/$1-ws"
fi
.deps/bin/micromamba run -p "$PWD/.deps/noetic" bash -ec '
base="$PWD/.deps/research"
case "$1" in
 FUEL|EPIC) ws="$PWD/.deps/$1-ws" ;;
 TARE|FALCON|FAEP) ws="$base/$1-ws" ;;
 *) exit 2;;
esac
source "$ws/devel/setup.bash"
if [[ $1 == FALCON || $1 == TARE ]]; then
 export LD_LIBRARY_PATH="$base/glog-prefix/lib:$base/TARE-ws/src/tare_planner/or-tools/lib:$LD_LIBRARY_PATH"
fi
export PYTHONPATH="$PWD/shared:$PWD/framework:$PYTHONPATH"
exec python -u scripts/native_planner.py "$@" "$ws"
' bash "$@"
