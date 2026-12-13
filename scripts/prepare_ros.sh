#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
case "${1:-}" in jazzy|ros2plan|rviz|noetic) ;; *) echo "choose jazzy, ros2plan, rviz or noetic"; exit 2 ;; esac
mkdir -p .deps runs/framework
export MAMBA_ROOT_PREFIX="$PWD/.deps/mamba"
if [[ ! -x .deps/bin/micromamba ]]; then
 wget -O .deps/micromamba.tar.bz2 https://micro.mamba.pm/api/micromamba/linux-64/2.10.0
 echo '9a97976244929bbae28fb1fae504e74a3e7e6d1932870e3a03321f01b7fbd07b  .deps/micromamba.tar.bz2' | sha256sum -c -
 tar -xjf .deps/micromamba.tar.bz2 -C .deps bin/micromamba
fi
if [[ ! -e .deps/$1/conda-meta/history ]]; then
 .deps/bin/micromamba create --no-rc -y -p "$PWD/.deps/$1" -f "docs/$1.lock"
fi
if [[ $1 == jazzy && ! -e .deps/bridge-libs/lib/libabsl_hash.so.2605.0.0 ]]; then
 python3 scripts/bridge_lib.py
fi
