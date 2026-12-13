#!/bin/bash
# Launch one isolated PX4 flight at a time with a paired Gazebo and RViz view.
set -euo pipefail
cd "$(dirname "$0")/.."
export EXPLAB_GUI=1 EXPLAB_ROS=2 EXPLAB_INSTANCE=7
out=${1:-runs/live-$(date +%Y%m%d-%H%M%S)}
if (($#)); then shift; fi
if (($#==0)); then set -- TARE FUEL FAEP FALCON EPIC; fi
: "${DISPLAY:?The desktop workflow requires an X11 display}"
[[ -x .deps/rviz/bin/rviz2 ]] || { echo "Run scripts/setup_office.sh desktop first" >&2; exit 1; }
declare -A requested
for name in "$@"; do
  case "$name" in TARE|FUEL|FAEP|FALCON|EPIC) ;; *) echo "Unknown planner $name" >&2; exit 2;; esac
  [[ -z ${requested[$name]:-} ]] || { echo "Duplicate planner $name" >&2; exit 2; }
  requested[$name]=1
done
exec 8>.deps/explab-gui.lock
flock -n 8 || { echo "Live viewer already running" >&2; exit 1; }
mkdir -p "$(dirname "$out")"
mkdir "$out"
rv=
stop_viewer() {
  if [[ -n $rv ]]; then
    kill "$rv" 2>/dev/null || true
    wait "$rv" || true
    rv=
  fi
}
trap 'stop_viewer; touch "$out/done"' EXIT
/usr/bin/python3 scripts/live_controls.py "$out" >"$out/controls.log" 2>&1 &
failed=0
for name in "$@"; do
  [[ ! -e "$out/stop" ]] || break
  frame=world
  if [[ "$name" == TARE ]]; then frame=map; fi
  echo "$name" > "$out/next"
  mv "$out/next" "$out/current"
  sed "s/Fixed Frame: map/Fixed Frame: $frame/" scripts/office.rviz >"$out/$name.rviz"
  ROS_DOMAIN_ID=97 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    RMW_IMPLEMENTATION="${EXPLAB_PLANNER_RMW:-rmw_cyclonedds_cpp}" \
    .deps/bin/micromamba run -p "$PWD/.deps/rviz" rviz2 -d "$out/$name.rviz" \
    -t "EXPLAB   /   $name   /   RViz2" >"$out/$name.rviz.log" 2>&1 &
  rv=$!
  .cpu/bin/python scripts/tile_live.py >"$out/$name.tile.log" 2>&1 &
  if ! .cpu/bin/python -m examples.native_sitl "$name" "$out/$name" --mission --steps 18000 >"$out/$name.log" 2>&1; then
    tail "$out/$name.log" >&2
    failed=1
  fi
  stop_viewer
done
exit "$failed"
