#!/usr/bin/env bash
# setup.sh: install or update kiwi-offload on a KiwiSDR's BeagleBone, a FlyDog SDR's Raspberry Pi or a Web-888 from a
# built release on GitHub, without building anything on a PC. Run it on the board:
#   curl -fsSL https://github.com/madpsy/kiwi-offload/releases/download/latest/setup.sh | sudo bash
#   curl -fsSL https://github.com/madpsy/kiwi-offload/releases/download/latest/setup.sh | sudo bash -s -- --dry-run
#   sudo ./setup.sh [--release TAG] [--tarball FILE] [install.sh options: --dir, --user, --no-start, --keep-logs, --dry-run]
# It downloads kiwi-offload-beagle.tar.gz and SHA256SUMS from the release TAG (default: latest, the build of the newest
# commit on main), checks the checksum, unpacks the tarball in a temporary directory and runs its tools/install.sh, which
# copies everything it needs into the install directory (default /home/debian/ko; FlyDog /home/pi/ko) and builds the
# kernel module (Beagle, Web-888) for its running kernel. One tarball for all boards: install.sh finds the board.
# --tarball FILE installs a tarball you already have (make dist / build.sh beagle) instead; its checksum is checked
# when a SHA256SUMS lies beside it.
set -euo pipefail

main() {
    local repo=${KO_REPO:-madpsy/kiwi-offload} tag=latest tarball="" pass=()
    local asset=kiwi-offload-beagle.tar.gz
    while [[ $# -gt 0 ]]; do
        case "$1" in
            --release) tag=${2:?--release needs a tag}; shift ;;
            --tarball) tarball=${2:?--tarball needs a file}; shift ;;
            -h|--help) sed -n '2,12p' "${BASH_SOURCE[0]}" 2>/dev/null | sed 's/^# \{0,1\}//' \
                           || echo "see https://github.com/$repo/blob/main/tools/setup.sh"; exit 0 ;;
            *) pass+=("$1") ;;
        esac
        shift
    done
    die() { printf 'setup.sh: %s\n' "$*" >&2; exit 1; }
    # the board (as install.sh and kbridge find it) and its system, which install.sh checks too: stop before downloading
    # anything, unless it is a dry run. A KiwiSDR's Beagle: Debian 11. A FlyDog's Raspberry Pi: Raspberry Pi OS 11, 32-bit.
    # A Web-888: Debian 11 or later, armhf.
    local os_id os_ver os_name model dry=0
    os_id=$(. /etc/os-release 2>/dev/null && echo "${ID:-}"); os_ver=$(. /etc/os-release 2>/dev/null && echo "${VERSION_ID:-}")
    os_name=$(. /etc/os-release 2>/dev/null && echo "${PRETTY_NAME:-}")
    model=$(tr -d '\0' 2>/dev/null < /proc/device-tree/model || true)
    [[ " ${pass[*]:-} " == *" --dry-run "* || " ${pass[*]:-} " == *" -n "* ]] && dry=1
    if [[ $model == *"Raspberry Pi"* ]]; then
        local arch
        arch=$(dpkg --print-architecture 2>/dev/null || echo unknown)
        if [[ ( $os_id != raspbian && $os_id != debian ) || $os_ver != 11 || $arch != armhf || $(uname -m) != armv7* ]] && ((!dry)); then
            die "kiwi-offload on a FlyDog needs Raspberry Pi OS 11 (bullseye), 32-bit (armhf, kernel armv7l), and this Pi
   runs ${os_name:-an unknown system} ($arch, kernel $(uname -m)). Nothing has been changed.
   It is built and tested for that system only (FlyDog's own image is Raspbian 11)."
        fi
    elif [[ -z $model || $model == *888* ]] && tr '\0' '\n' 2>/dev/null < /proc/device-tree/compatible | grep -qx 'xlnx,zynq-7000'; then
        if [[ $os_id != debian || ! $os_ver =~ ^[0-9]+$ || $os_ver -lt 11 ]] && ((!dry)); then
            die "kiwi-offload on a Web-888 needs Debian 11 or later (armhf), and this one runs ${os_name:-an unknown system}.
   Nothing has been changed."
        fi
    elif [[ $os_id != debian || $os_ver != 11 ]] && ((!dry)); then
        die "kiwi-offload needs Debian 11 (bullseye), and this Beagle runs ${os_name:-an unknown system}.
   Nothing has been changed. Upgrade the Beagle to Debian 11 first with the official KiwiSDR process:
   https://forum.kiwisdr.com/index.php?p=/discussion/3096/debian-11-upgrade-for-kiwis-using-beaglebone-green-black/p1
   then run this again."
    fi
    for t in tar sha256sum; do command -v "$t" >/dev/null || die "$t not found"; done

    # (global, not local: the EXIT trap runs after main has returned)
    tmp=$(mktemp -d "${TMPDIR:-/tmp}/kiwi-offload-setup.XXXXXX")
    trap 'rm -rf "$tmp"' EXIT

    if [[ -n $tarball ]]; then
        [[ -f $tarball ]] || die "no such file: $tarball"
        cp "$tarball" "$tmp/$asset"
        local sums
        sums="$(dirname "$tarball")/SHA256SUMS"
        if [[ -f $sums ]] && grep -q " [* ]\?$(basename "$tarball")\$" "$sums"; then
            grep " [* ]\?$(basename "$tarball")\$" "$sums" | sed "s| [* ]\?$(basename "$tarball")\$|  $asset|" > "$tmp/SHA256SUMS"
            (cd "$tmp" && sha256sum -c --quiet SHA256SUMS) || die "$tarball does not match $sums"
            echo "== $tarball: checksum OK"
        else
            echo "== $tarball (no SHA256SUMS beside it: not checked)"
        fi
    else
        local base="https://github.com/$repo/releases/download/$tag"
        fetch() {   # URL FILE
            if command -v curl >/dev/null; then curl -fsSL --retry 3 -o "$2" "$1"
            elif command -v wget >/dev/null; then wget -q -O "$2" "$1"
            else die "neither curl nor wget found (apt-get install curl)"; fi
        }
        echo "== downloading $asset from $base"
        fetch "$base/SHA256SUMS" "$tmp/SHA256SUMS.all" || die "could not download $base/SHA256SUMS"
        fetch "$base/$asset" "$tmp/$asset" || die "could not download $base/$asset"
        grep " [* ]\?$asset\$" "$tmp/SHA256SUMS.all" > "$tmp/SHA256SUMS" || die "SHA256SUMS of release $tag has no $asset"
        # (a release being replaced by a newer build has, for a few seconds, a tarball and SHA256SUMS of different builds)
        (cd "$tmp" && sha256sum -c --quiet SHA256SUMS) \
            || die "$asset does not match the release's SHA256SUMS (a new build being uploaded? try again in a minute)"
        echo "== checksum OK"
    fi

    mkdir "$tmp/x"
    tar -xzf "$tmp/$asset" -C "$tmp/x" || die "could not unpack $asset"
    local dirs=("$tmp"/x/*/)
    [[ ${#dirs[@]} -eq 1 && -x ${dirs[0]}tools/install.sh ]] || die "$asset is not a kiwi-offload release (no */tools/install.sh)"
    echo "== kiwi-offload $(cat "${dirs[0]}VERSION" 2>/dev/null || echo '(no VERSION)'): running its tools/install.sh ${pass[*]}"
    "${dirs[0]}tools/install.sh" "${pass[@]}"
}

# (everything in main: piped into bash, nothing runs before the whole script has arrived)
main "$@"
