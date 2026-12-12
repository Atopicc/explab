#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
data=$PWD/runs/framework/EPIC/garage.download
if ! test -f "$data"; then
 wget -T 60 -t 2 -O "$data" 'https://drive.usercontent.google.com/download?id=1nvXdB-uCoQqOKGD0TCK1jATvwqg9Nckq&export=download&confirm=t'
fi
echo "1f87e77d3e07395426ce216660ecd26473be45f42240e13e147490eb32c88bca  $data" | sha256sum -c -
dir=.deps/EPIC-ws/src/MARSIM/map_generator/resource
mkdir -p "$dir"
if ! test -e "$dir/garage.pcd"; then ln -s "$data" "$dir/garage.pcd"; fi
