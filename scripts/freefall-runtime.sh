#!/usr/bin/env bash
# Pinned release. Verify installed files even when the original archive is absent.
set -euo pipefail
source "$(dirname -- "$0")/env.sh"
release=freefall-v0.4.2-linux-x86_64
target="vendor/$release"
archive="downloads/$release.tar.gz"
checksum=b6c20752ad7b35f418985ff8a6f912db4b84393e2c752e9493be5b0005e9795b
verify_freefall() {
    (cd "$1" && test -x freefall && test -x freefall-rtc && test -x freefall-wayland && sha256sum -c --quiet <<'HASHES'
4aee022875f4a97606c823966e6ae873432e5776f684eaca6947218afbe1414a  freefall
35bc1ee4aef2498982ccb1bbce032cd837893fae3f8af057da2a5f544ad5c2ac  freefall-rtc
ff8f4b97a5c956a7ff36d411fbf9a20783b2035c162028c00b6536a264677e36  freefall-wayland
da3633cde9e25125149335c0b0110cd85ea8cebf8797fffeae14712de4aa6af0  LICENSE
HASHES
    )
}
if [[ "${1:-verify}" == --fetch && ! -e "$target/freefall-wayland" ]]; then
    stage=$(mktemp -d "$TMPDIR/freefall-XXXXXXXX")
    trap 'rm -rf -- "$stage"' EXIT
    if [[ ! -f "$archive" ]]; then
        archive="$stage/release.tar.gz"
        curl -fL "https://github.com/colonelpanic8/freefall/releases/download/v0.4.2/$release.tar.gz" -o "$archive"
    fi
    printf '%s  %s\n' "$checksum" "$archive" | sha256sum -c -
    tar -xzf "$archive" -C "$stage" "$release"/{freefall,freefall-rtc,freefall-wayland,LICENSE}
    verify_freefall "$stage/$release"
    mkdir -p vendor
    if [[ -d "$target" ]]; then
        # Earlier installations shipped only the main executable and RTC worker.
        mv "$stage/$release/freefall-wayland" "$target/"
    else
        mv -T "$stage/$release" "$target"
    fi
fi
verify_freefall "$target" || { echo 'Freefall 运行文件缺失或校验失败，请运行 bash install.sh' >&2; exit 1; }
