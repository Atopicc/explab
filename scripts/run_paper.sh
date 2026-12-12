#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/.."
case "$1" in
 FUEL) topic=/state_ukf/odom ;;
 EPIC) topic=/quad_0/lidar_slam/odom ;;
 *) exit 2 ;;
esac
.deps/bin/micromamba run -p "$PWD/.deps/noetic" bash -ec '
source ".deps/$1-ws/devel/setup.bash"
exec python scripts/run_paper.py "$@"
' bash "$@"
.cpu/bin/python -m examples.bag_report "$2/native.bag" --topic "$topic" --out "$2/report"
