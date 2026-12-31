#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p .field-deps
ln -sfnT "$HOME/cym_ws/envs/tianji/lib/python3.12/site-packages/pyrealsense2" .field-deps/pyrealsense2
export PYTHONPATH="$PWD:$PWD/src:$PWD/openrail:$PWD/.field-deps"
"$HOME/cym_ws/envs/openrail/bin/python" -c 'import pyrealsense2'
export BOX600_TASK="${1:-F5}"
case "$BOX600_TASK" in F5|F6) ;; *) exit 2;; esac
cp configs/robots/tianji/box600-{f5-field.yaml,f6-field.yaml,language.json} openrail/conf/
exec "$HOME/cym_ws/envs/openrail/bin/python" -Bu -m adapters.openrail.box600_field
