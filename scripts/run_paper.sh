#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/.."
case "$1" in
 FUEL|FAEP) topic=/state_ukf/odom ;;
 EPIC) topic=/quad_0/lidar_slam/odom ;;
 *) exit 2 ;;
esac
.deps/bin/micromamba run -p "$PWD/.deps/noetic" bash -ec '
ws=".deps/$1-ws"
if [[ $1 == FAEP ]]; then ws=".deps/research/FAEP-ws"; fi
source "$ws/devel/setup.bash"
exec python scripts/run_paper.py "$@"
' bash "$@"
if grep -q "process has died" "$2/launch.log"; then echo "Native planner process died. See $2/launch.log" >&2; exit 1; fi
.cpu/bin/python -m examples.bag_report "$2/native.bag" --topic "$topic" --out "$2/report"
