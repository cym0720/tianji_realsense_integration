#!/bin/bash
set -eu
cd "$(dirname "$0")"
r=$PWD/openrail/openrail
b=$HOME/cym_ws/tianji_v2_field/pi05-box600
export PYTHONPATH="$PWD:$PWD/src:$r"
cp configs/robots/tianji/box600-f5-isolated.yaml "$r/conf/"
exec "$HOME/cym_ws/envs/openrail/bin/python" -u -m adapters.openrail.box600_isolated --config "$r/conf/box600-f5-isolated.yaml" --bundle "$b" --replay "$b/live-F5-20261231-174039/000-8280664511830.input.npz"
