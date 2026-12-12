#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/.."
exec 9>.deps/explab-sitl.lock
flock -n 9 || { echo "EXPLAB SITL instance 7 is busy" >&2; exit 1; }
for f in .deps/{jazzy/bin/gz,dds/bin/MicroXRCEAgent,messages/share/px4_msgs/local_setup.bash,PX4-Autopilot/build/px4_sitl_default/bin/px4}; do
 test -f "$f" || { echo "missing $f"; exit 77; }
done
.deps/bin/micromamba run -p "$PWD/.deps/jazzy" bash -ec '
source .deps/messages/share/px4_msgs/local_setup.bash
source .deps/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh
export LD_LIBRARY_PATH="$PWD/.deps/bridge-libs/lib:$PWD/.deps/messages/lib:$LD_LIBRARY_PATH"
export PYTHONPATH="$PWD/.deps/messages/lib/python3.12/site-packages:$PYTHONPATH"
exec python scripts/sitl_observe.py "$@"
' bash "${1:-runs/sitl-$(date +%s)}" "${@:2}"
