#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p .field-deps
ln -sfnT "$HOME/cym_ws/envs/tianji/lib/python3.12/site-packages/pyrealsense2" .field-deps/pyrealsense2
if [[ ${1:-} == F5 ]]; then shift; fi
mode=${1:-}
if [[ $mode == --workspace-control ]]; then mode=--workspace; fi
rail="$PWD/openrail"
if [[ $mode == --workspace ]]; then rail="$HOME/cym_ws/openrail"; fi
export PYTHONPATH="$PWD:$PWD/src:$rail:$PWD/.field-deps"
"$HOME/cym_ws/envs/openrail/bin/python" -c 'import pyrealsense2'
export BOX600_TASK=F5
if [[ $mode == --workspace ]]; then
    cp configs/robots/tianji/box600-{f5-field.yaml,language.json} "$rail/conf/"
    exec "$HOME/cym_ws/envs/openrail/bin/python" -Bu -m adapters.openrail.box600_field "$@"
fi
if [[ ${1:-} == --check-reset || ${1:-} == --help ]]; then
    exec "$HOME/cym_ws/envs/openrail/bin/python" -Bu -m adapters.openrail.box600_field "$@"
fi
cp configs/robots/tianji/box600-{f5-field.yaml,f6-field.yaml,language.json} openrail/conf/
# Only the private field deployment: preserve the old Observe page's 8765.
"$HOME/cym_ws/envs/openrail/bin/python" -c 'from pathlib import Path
p=Path("openrail/web_client/static/constants.js")
s=p.read_text()
assert "${WS_HOSTNAME}:8765`" in s or "${WS_HOSTNAME}:18765`" in s
p.write_text(s.replace("${WS_HOSTNAME}:8765`", "${WS_HOSTNAME}:18765`"))'
exec "$HOME/cym_ws/envs/openrail/bin/python" -Bu -m adapters.openrail.box600_field "$@"
