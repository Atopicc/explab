#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
case ${1:-headless} in headless|desktop) ;; *) echo 'Usage: scripts/setup_office.sh [headless|desktop]' >&2; exit 2;; esac
for tool in git wget tar bzip2 flock python3 make; do command -v "$tool" >/dev/null; done
[[ "$PWD" != *" "* ]] || { echo 'Use a checkout path without spaces.' >&2; exit 1; }
scripts/setup.sh cpu
.cpu/bin/python -m pip install -r docs/bags.lock
scripts/prepare_ros.sh jazzy
scripts/prepare_ros.sh ros2plan
scripts/build_agent.sh
scripts/build_px4.sh
scripts/build_observer.sh
scripts/build_ros2.sh
.cpu/bin/python scripts/fetch_scenes.py
if [[ ${1:-} == desktop ]]; then
  scripts/prepare_ros.sh rviz
  .cpu/bin/python -m pip install python-xlib==0.33 six==1.17.0
  /usr/bin/python3 -c 'import gi; gi.require_version("Gtk","3.0")'
fi
