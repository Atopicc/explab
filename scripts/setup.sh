#!/bin/bash
set -eu
for env in cpu rt gpu; do
 p=".$env/bin/python"
 if [[ $env == rt ]]; then
 "$p" -m pip install -e ./shared -e './runtime[test]'
 "$p" -I -c 'import explab_runtime,importlib.util as u;assert all(u.find_spec(x) is None for x in ("torch","explab_framework","gymnasium","stable_baselines3"))'
 else
 "$p" -m pip install -e './shared[test]' -e './framework[test]'
 "$p" -c 'import explab,explab_framework'
 fi
 "$p" -m pip freeze --exclude-editable > docs/$env.lock
done
