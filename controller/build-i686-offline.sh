#!/usr/bin/env bash
# Build and stage a candidate from a committed revision; never install/start it.
set -euo pipefail
if [[ $# != 4 ]]; then
    printf 'usage: %s COMMIT SDK_GIT_REPO REVIEW_BUNDLE OUTPUT_DIR\n' "$0" >&2
    exit 2
fi
repo=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)
rev=$(git -C "$repo" rev-parse --verify "$1^{commit}")
sdk_repo=$(realpath "$2")
bundle=$(realpath "$3")
out=$(realpath -m "$4")
case "$out/" in "$bundle/"*) printf 'output must not be inside the review bundle\n' >&2; exit 2;; esac
image=sha256:9c463ab49cfbe84d3b9f1158f228cdfe348bef431e1d614c53690bc4d34cde90
[[ $(docker image inspect --format '{{.Architecture}}' "$image") == 386 ]]
sdk=$(git -C "$repo" rev-parse "$rev:third_party/TJ_FX_ROBOT_CONTRL_SDK")
# Reject unlisted packages; dpkg must see exactly the audited set.
(
  cd "$bundle"
  mapfile -t listed < <(LC_ALL=C sort -u SHA256SUMS | cut -c67-)
  mapfile -t actual < <(printf '%s\n' debs/*.deb | LC_ALL=C sort)
  [[ ${#listed[@]} == 23 && ${#actual[@]} == 23 ]]
  diff <(printf '%s\n' "${listed[@]}" | LC_ALL=C sort) <(printf '%s\n' "${actual[@]}")
  for file in "${actual[@]}"; do [[ -f $file && ! -L $file ]]; done
  sha256sum --strict --quiet -c SHA256SUMS
)
mkdir "$out"
mkdir "$out/work" "$out/evidence"
git -C "$repo" archive "$rev" | tar -x -C "$out/work"
git -C "$sdk_repo" archive "$sdk" contrlSDK100343 | tar -x -C "$out/work"
printf 'commit=%s\nsdk=%s\nimage=%s\n' "$rev" "$sdk" "$image" > "$out/evidence/versions"
docker run --rm --pull=never --network none \
  -v "$bundle/debs:/debs:ro" -v "$out:/build" -w /build/work "$image" bash -euxo pipefail -c '
  logs=/build/evidence
  trap '\''chown -R "$(stat -c %u:%g /build)" /build'\'' EXIT
  dpkg -i /debs/*.deb > "$logs/install.log" 2>&1
  g++ --version >> "$logs/versions"
  getconf GNU_LIBC_VERSION >> "$logs/versions"
  sdk_dir=$PWD/contrlSDK100343
  (cd "$sdk_dir" && g++ -std=gnu++11 *.cpp -Wall -O2 -fPIC -shared -o libMarvinSDK.so -lpthread -lrt -DCMPL_LIN) > "$logs/sdk.log" 2>&1
  origin="\$\$ORIGIN/../lib"
  make -C controller -j2 SDK_DIR="$sdk_dir" SDK_RPATH="$origin" build/tianji_check drag-service > "$logs/candidate.log" 2>&1
  tests=(boot-retry-test status-test ag-test observer-test arm-clear-test drag-test ag-monitor-test
         reboot-recovery-test session-marker-test telemetry-snapshot-test telemetry-capture-test
         telemetry-service-test shared-telemetry-test control-test control-coordinator-test
         control-executor-test control-limits-test control-motion-sdk-test control-pipeline-test
         d3-runtime-test ag-recovery-test drag-fault-recovery-test service-runtime-test)
  for target in "${tests[@]}"; do
    make -C controller SDK_DIR="$sdk_dir" "$target" > "$logs/$target.log" 2>&1
    printf "PASS %s\n" "$target" >> "$logs/tests.summary"
  done
  controller/build/test_shared_telemetry --rate-probe > "$logs/rate.csv" 2> "$logs/rate.log"
  package=/build/candidate
  for pair in "startup:tianji_check" "drag:button_drag_service"; do
    name=${pair%%:*}; binary=${pair#*:}
    base="$package/mnt/cym-tianji-$name"
    install -Dm755 "controller/build/$binary" "$base/bin/$binary"
    install -Dm755 "controller/deploy/run-$name" "$base/bin/run-$name"
    install -Dm644 "$sdk_dir/libMarvinSDK.so" "$base/lib/libMarvinSDK.so"
    install -Dm644 "controller/deploy/cym-tianji-$name.conf" "$package/etc/init/cym-tianji-$name.conf"
    readelf -h "$base/bin/$binary" "$base/lib/libMarvinSDK.so" > "$logs/$name-elf.log"
    readelf -l "$base/bin/$binary" > "$logs/$name-loader.log"
    readelf --version-info "$base/bin/$binary" "$base/lib/libMarvinSDK.so" > "$logs/$name-symbol-versions.log"
    readelf -d "$base/bin/$binary" > "$logs/$name-dynamic.log"
    grep -F "Library runpath: [\$ORIGIN/../lib]" "$logs/$name-dynamic.log"
    ! grep -q "(RPATH)" "$logs/$name-dynamic.log" || exit 1
    env -i PATH=/usr/bin:/bin ldd "$base/bin/$binary" > "$logs/$name-deps.log"
    ! grep -q "not found" "$logs/$name-deps.log" || exit 1
    grep -F "libMarvinSDK.so => $base/bin/../lib/libMarvinSDK.so" "$logs/$name-deps.log"
  done
  install -Dm644 controller/deploy/startup.logrotate "$package/mnt/cym-tianji-startup/etc/startup.logrotate"
  install -Dm644 controller/deploy/cym-tianji-drag.logrotate "$package/mnt/cym-tianji-drag/etc/drag.logrotate"
  install -Dm644 controller/deploy/drag.env.example "$package/mnt/cym-tianji-drag/etc/drag.env.example"
'
(
    cd "$out/candidate"
    find . -type f -print0 | LC_ALL=C sort -z | xargs -0 sha256sum > "$out/evidence/package.sha256"
    sha256sum --quiet -c "$out/evidence/package.sha256"
)
tar --numeric-owner --owner=0 --group=0 -C "$out" -czf "$out/tianji-v2-${rev:0:12}-i686-offline-candidate.tar.gz" candidate evidence/versions evidence/package.sha256
printf 'Offline artifacts only: %s\n' "$out"
