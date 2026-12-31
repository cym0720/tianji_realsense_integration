#!/usr/bin/env bash
# Run on MD, from the integration checkout. No control endpoint is opened.
set -euo pipefail
umask 077
if [[ $# != 2 ]]; then echo "Usage: $0 NEW_OUTPUT_DIR COUNT" >&2; exit 2; fi
b=$HOME/cym_ws/tianji_v2_field
box=$b/pi05-box600
repo=$(cd -- "$(dirname -- "$0")/../.." && pwd)
openrail=${OPENRAIL_ROOT:-$b/proxy-65b62bc.yjXHmqHT/openrail}
export PYTHONPATH="$openrail:$repo/src:$repo:$HOME/cym_ws/envs/tianji/lib/python3.12/site-packages"
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
unset SSHPASS
if [[ ${BOX600_PASSWORD_STDIN:-0} == 1 ]]; then
  IFS= read -r FIELD_SSH_PASSWORD
else
  IFS= read -rs -p 'Controller SSH 密码（仅用于只读检查和校时）: ' FIELD_SSH_PASSWORD </dev/tty
  printf '\n'
fi
export FIELD_SSH_PASSWORD SSH_ASKPASS_REQUIRE=force
export SSH_ASKPASS="$b/post-switch.OITzxBv4/field-askpass"
exec 9>"$b/.field-test.lock"
flock -n 9 || { echo '现场锁已被占用' >&2; exit 2; }
cd "$repo"
idle() {
  shopt -s nullglob
  local devs=(/dev/video*)
  (( ${#devs[@]} > 0 )) || return 2
  command -v fuser >/dev/null || return 2
  if fuser "${devs[@]}"; then return 2; fi
  ssh -T -F configs/robots/tianji/ssh_config -o StrictHostKeyChecking=yes -o ConnectTimeout=5 -o NumberOfPasswordPrompts=1 tianji-controller \
    'set -e; ss -ltn | grep -q ":5761[[:space:]]"; rows=$(ss -tan); if printf "%s\n" "$rows" | grep -E ":5761[[:space:]]" | grep -vE "^(LISTEN|TIME-WAIT)[[:space:]]"; then exit 2; fi'
}
idle || { echo '不能确认相机／5761 空闲，未启动。' >&2; exit 2; }
finish() {
  local rc=$?
  trap - EXIT
  if idle; then echo '已核验相机与 5761 释放。'; else echo '未确认资源释放，不要重开采集。' >&2; ((rc)) || rc=3; fi
  exit "$rc"
}
trap finish EXIT
trap ':' INT
"$HOME/cym_ws/envs/openrail/bin/python" -u -m adapters.openrail.box600_live_diagnostic \
  --model-dir "$(<"$box/checked-model-path")" --model-python "$box/box600-locked/bin/python" \
  --camera-config "$box/probe.xLGeRGQn/cameras.box600.field.yaml" \
  --assumptions "$repo/configs/robots/tianji/box600-diagnostic.json" \
  --output "$1" --count "$2" --confirm-exclusive-devices
