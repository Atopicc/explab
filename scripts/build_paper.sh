#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/.."
case "$1" in
 FUEL) sha=662dd23c7b52b258d3c4a0155ff6632118e8984f; org=HKUST-Aerial-Robotics; hash=ce1f3af33e4e5a3237fa6ed4eb293827305a34a7b17f5e5db73b2fa298ccf851 ;;
 EPIC) sha=d73c3150e57d669ac21bcad5c859f52c2827c9ba; org=Robotics-STAR-Lab; hash=a4894b941e57bcdcec8a3731f1d0097621579edacf84579298d71bff9b5a3843 ;;
 *) exit 2 ;;
esac
archive=$PWD/runs/framework/$1/src.tar.gz
mkdir -p "$(dirname "$archive")"
if ! test -f "$archive"; then wget -O "$archive" "https://codeload.github.com/$org/$1/tar.gz/$sha"; fi
echo "$hash  $archive" | sha256sum -c -
ws=$PWD/.deps/$1-ws
if ! test -d "$ws/src"; then
 mkdir -p "$ws/src"
 dest=$ws/src
 if [[ $1 == EPIC ]]; then dest=$ws; fi
 tar -xzf "$archive" --strip-components=1 -C "$dest"
fi
python3 scripts/paper_compat.py "$ws/src"
if [[ ${EXPLAB_SOURCE_ONLY:-0} == 1 ]]; then exit 0; fi
.deps/bin/micromamba run -p "$PWD/.deps/noetic" bash -ec '
cd "$1"
export CPLUS_INCLUDE_PATH="$CONDA_PREFIX/include/eigen3:$CONDA_PREFIX/include"
python -c "import em;assert hasattr(em, \"RAW_OPT\")" || python -m pip install --no-deps --force-reinstall empy==3.3.4
catkin config --extend "$CONDA_PREFIX" --skiplist rviz_plugins multi_map_server --cmake-args -DCATKIN_ENABLE_TESTING=OFF -DCMAKE_CXX_STANDARD=17 -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DCMAKE_POLICY_DEFAULT_CMP0167=OLD -DPYTHON_EXECUTABLE="$CONDA_PREFIX/bin/python" -DCMAKE_C_FLAGS=-fcommon -UCMAKE_PREFIX_PATH
catkin build --no-status --no-notify --summarize --continue-on-failure -j2 -p2
' bash "$ws"
