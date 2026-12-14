#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
case "${1:-cpu}" in
  cpu) wheel=2.15.0+cpu ;;
  cu130) wheel=2.14.1+cu130 ;;
  *) echo "Usage: $0 [cpu|cu130]" >&2; exit 2 ;;
esac
backend=${1:-cpu}
venv=.deps/topology-$backend
"${PYTHON:-python3}" -m venv "$venv"
py="$venv/bin/python"
"$py" -m pip install --index-url "https://download.pytorch.org/whl/$backend" "torch==$wheel"
"$py" -m pip install -r docs/topology.lock -e ./shared -e ./framework
"$py" -m pip check
"$py" -m pip freeze --exclude-editable > "$venv/freeze.txt"
if [[ $backend != cpu ]]; then
  "$py" -c 'import torch; print(torch.cuda.get_device_name(0))'
fi
"$py" scripts/topology_sources.py
