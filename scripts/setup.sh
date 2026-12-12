#!/bin/bash
set -eu
cd "$(dirname "$0")/.."
mkdir -p runs
for env in "${@:-cpu}"; do
 case "$env" in
  rt) target='./runtime[test]' ;;
  gpu) target='./framework[gpu,test]' ;;
  rl) target='./framework[rl,gpu,test]' ;;
  cpu) target='./framework[test]' ;;
  *) exit 2 ;;
 esac
 "${PYTHON:-python3}" -m venv ".$env"
 p=".$env/bin/python"
 if [[ "$env" == rl ]]; then
  "$p" -m pip install --index-url https://download.pytorch.org/whl/cpu "$(grep '^torch==' docs/rl.lock)"
 fi
 "$p" -m pip install -r "docs/$env.lock" -e './shared[test]' -e "$target"
 "$p" -m pip check
 "$p" -m pip freeze --exclude-editable > "runs/$env.freeze"
done
