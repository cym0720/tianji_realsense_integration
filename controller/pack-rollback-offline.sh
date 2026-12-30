#!/usr/bin/env bash
# Package an already exported, audited baseline. Does not connect, install or start.
set -euo pipefail
if [[ $# != 3 ]]; then
    printf 'usage: %s EXPORTED_ROOT SHA256SUMS OUTPUT_TAR_GZ\n' "$0" >&2
    exit 2
fi
root=$(realpath "$1")
manifest=$(realpath "$2")
out=$(realpath -m "$3")
[[ $root != / && -d $root && ! -e $out ]]
case "$out" in "$root/"*) exit 2;; esac
# Include the dependencies from the actual process maps, wherever installed.
# Only ordinary files in explicitly reviewed persistent paths are accepted.
work=$(mktemp -d)
staged=''
trap 'if [[ -n $staged ]]; then rm -f -- "$staged"; fi; rm -rf -- "$work"' EXIT
cd "$root"
while IFS= read -r line || [[ -n $line ]]; do
    [[ $line =~ ^([a-f0-9]{64})[[:space:]][[:space:]]([a-zA-Z0-9_.+/-]+)$ ]] || exit 2
    path=${BASH_REMATCH[2]}
    case "$path" in
      etc/init/cym-tianji-drag.conf|etc/init/cym-tianji-startup.conf|mnt/*) ;;
      *) exit 2;;
    esac
    case "/$path/" in
      */../*|*/./*|*//*|*/logs/*|*/drag.pending*|*/cym-tianji-startup.passed*|*/cym-tianji-startup.started*|*/cym-tianji-reboot-fenced*) exit 2;;
    esac
    [[ -f $path && $(realpath "$path") == "$root/$path" ]]
    printf '%s\n' "$line" >> "$work/SHA256SUMS"
    printf '%s\n' "$path" >> "$work/paths"
done < "$manifest"
[[ -s $work/paths ]]
[[ $(sort -u "$work/paths" | wc -l) -eq $(wc -l < "$work/paths") ]]
for path in etc/init/cym-tianji-{drag,startup}.conf \
    mnt/cym-tianji-drag/{bin/run-drag,bin/button_drag_service,etc/drag.env,etc/drag.logrotate} \
    mnt/cym-tianji-startup/{bin/run-startup,bin/tianji_check,etc/startup.logrotate}; do
    grep -Fxq -- "$path" "$work/paths"
done
grep -Eq '(^|/)libMarvinSDK\.so$' "$work/paths"
sha256sum --strict --quiet -c "$work/SHA256SUMS"
staged=$(mktemp -- "$(dirname "$out")/.tianji-rollback.XXXXXX")
tar -czf "$staged" -T "$work/paths" -C "$work" SHA256SUMS
mkdir "$work/verify"
tar -xzf "$staged" -C "$work/verify"
(cd "$work/verify" && sha256sum --strict --quiet -c SHA256SUMS)
# Publish only after verification, without replacing an existing archive.
ln -T -- "$staged" "$out"
printf 'Verified offline rollback archive: %s\n' "$out"
