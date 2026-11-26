#!/usr/bin/env bash
# build.sh: build everything kiwi-offload needs, on a Linux PC (x86-64 or arm64).
#
#   ./build.sh            the board release (build/kiwi-offload-<version>.tar.gz) and the HPSDR bridge for this PC
#   ./build.sh beagle     only the board release (the KiwiSDR's Beagle, the FlyDog's Pi and the Web-888: one tarball; with the
#                         FlyDog's HPSDR bridge, static armhf, and its FPGA image if firmware/ has it)
#   ./build.sh hpsdr      only the HPSDR bridge (build/host/kiwi-hpsdr-bridge_<arch>, kiwi-hpsdr-client_<arch>)
#   ./build.sh kradio     only kradio, the shared-memory streams (build/host/kradio_<arch>, kr_probe_<arch>)
#                         (hpsdr, kradio: HOST_CC=arm-linux-gnueabihf-gcc HOST_ARCH=armhf cross-builds them, e.g. for a 32-bit Pi)
#   ./build.sh test       the host-side tests (GPS maths, kweb DSP, kbridge framing, the attenuator, HPSDR framing, kradio)
#   ./build.sh clean      remove build/ (the downloaded PRU toolchain in vendor/ is kept)
#
# Not built here:
#   - the FPGA image: prebuilt in firmware/ (rebuilding needs Vivado 2024.2: tools/vivado_build.sh, see README.md)
#   - the kodma kernel module: it must match the Beagle's running kernel, so tools/install.sh builds it on the Beagle
#
# Needs: make, gcc, g++, curl, tar, xz, sha512sum and the ARM cross compilers (Debian/Ubuntu:
#   sudo apt install build-essential curl xz-utils gcc-arm-linux-gnueabihf g++-arm-linux-gnueabihf).
# The GNU PRU toolchain is downloaded into vendor/gnupru/ on first use (checksum verified), unless PRU_CC is set.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
ROOT=$PWD

GNUPRU_VER=2026.05
GNUPRU_URL=https://github.com/dinuxbg/gnupru/releases/download/$GNUPRU_VER
declare -A GNUPRU_SHA512=(
    [amd64]=391ea6f22ae6abed6d388048d19405957dcab3402ecbd25a253b15487786c20cd11fcf21d63350b198dec98530adf191b16808daeeb37fb17bd4dea84808d27b
    [aarch64]=c4a9eb75a9c7bbd16e0c391c015285dad4e35e5052413edc5dc092c76b488b44dee7d18d2a35a1a26909b406db32d9bfaad5033ff9977914b69b6eb5b2d8170d
)
CROSS=${CROSS:-arm-linux-gnueabihf-}
JOBS=${JOBS:-$(nproc)}

say()  { printf '\n==> %s\n' "$*"; }
die()  { printf 'build.sh: %s\n' "$*" >&2; exit 1; }
need() { command -v "$1" >/dev/null 2>&1 || die "$1 not found${2:+ ($2)}"; }

check_common() {
    for t in make gcc g++ tar; do need "$t" "sudo apt install build-essential"; done
}

check_beagle() {
    check_common
    need curl "sudo apt install curl"
    need "${CROSS}gcc" "sudo apt install gcc-arm-linux-gnueabihf"
    need "${CROSS}g++" "sudo apt install g++-arm-linux-gnueabihf"
}

# GNU PRU toolchain (no distribution packages it): the prebuilt release for this machine, into vendor/gnupru/
pru_toolchain() {
    if [[ -n ${PRU_CC:-} ]]; then
        [[ -x $PRU_CC ]] || die "PRU_CC=$PRU_CC is not executable"
        return
    fi
    PRU_CC=$ROOT/vendor/gnupru/pru-elf/bin/pru-gcc
    [[ -x $PRU_CC ]] && return
    local arch
    case $(uname -m) in
        x86_64) arch=amd64 ;;
        aarch64|arm64) arch=aarch64 ;;
        *) die "no prebuilt GNU PRU toolchain for $(uname -m): build it from github.com/dinuxbg/gnupru and set PRU_CC" ;;
    esac
    need xz "sudo apt install xz-utils"; need sha512sum
    local tarball=pru-elf-$GNUPRU_VER.$arch.tar.xz
    say "GNU PRU toolchain $GNUPRU_VER ($arch) -> vendor/gnupru/"
    mkdir -p vendor/gnupru
    curl -fSL --progress-bar -o "vendor/gnupru/$tarball.part" "$GNUPRU_URL/$tarball"
    echo "${GNUPRU_SHA512[$arch]}  vendor/gnupru/$tarball.part" | sha512sum -c --quiet - \
        || { rm -f "vendor/gnupru/$tarball.part"; die "checksum mismatch for $tarball"; }
    mv "vendor/gnupru/$tarball.part" "vendor/gnupru/$tarball"
    tar -xJf "vendor/gnupru/$tarball" -C vendor/gnupru
    [[ -x $PRU_CC ]] || die "unpacked $tarball but found no $PRU_CC"
}

build_beagle() {
    check_beagle
    pru_toolchain
    say "board release (kbridge, kweb, PRU firmware, web decoders, FPGA images, eCPU code, kodma source, FlyDog HPSDR bridge)"
    make -j"$JOBS" CROSS="$CROSS" PRU_CC="$PRU_CC" bridge pru wasm hpsdr-pi
    make -j"$JOBS" -C kweb CROSS="$CROSS"
    make CROSS="$CROSS" PRU_CC="$PRU_CC" dist
}

# HOST_CC / HOST_ARCH: cross-build the PC programs (the release's armhf ones); unset: for this machine
host_make() {   # dir
    make -C "$1" clean >/dev/null 2>&1 || true          # (the objects may be another architecture's: a few seconds)
    if [[ -n ${HOST_ARCH:-} ]]; then
        make -j"$JOBS" -C "$1" CC="${HOST_CC:-gcc}" ARCH="$HOST_ARCH"
    else
        make -j"$JOBS" -C "$1"
    fi
}

build_hpsdr() {
    check_common
    say "HPSDR bridge for ${HOST_ARCH:-this machine}"
    host_make host/hpsdr
    mkdir -p build/host
    cp host/hpsdr/build/kiwi-hpsdr-bridge_* host/hpsdr/build/kiwi-hpsdr-client_* build/host/
    ls -1 build/host/
}

build_kradio() {
    check_common
    say "kradio for ${HOST_ARCH:-this machine}"
    host_make host/kradio
    mkdir -p build/host
    cp host/kradio/build/kradio_* host/kradio/build/kr_probe_* build/host/
    ls -1 build/host/
}

run_tests() {
    check_common
    say "tests: GPS maths"
    make kgps_test
    say "tests: kweb DSP"
    make -C kweb test
    say "tests: kbridge group framing"
    make kwf_test
    say "tests: the Web-888's automatic attenuator"
    make kattn_test
    say "tests: the kiwi-offload command's health verdict"
    make kctl_test
    say "tests: HPSDR protocol 1 framing, kbridge stream framing"
    host/hpsdr/test/run.sh
    say "tests: kradio (against a fake kbridge)"
    host/kradio/test/run.sh
}

what=${1:-all}
case $what in
    all)    build_beagle; build_hpsdr ;;
    beagle) build_beagle ;;
    hpsdr)  build_hpsdr ;;
    kradio) build_kradio ;;
    test)   run_tests ;;
    clean)  rm -rf build; make -C host/hpsdr clean >/dev/null 2>&1 || true; make -C host/kradio clean >/dev/null 2>&1 || true; exit 0 ;;
    -h|--help|help) sed -n '2,/^set -euo/p' "$0" | sed '$d; s/^# \{0,1\}//'; exit 0 ;;
    *) die "unknown target '$what' (all | beagle | hpsdr | test | clean | help)" ;;
esac

if [[ $what == all || $what == beagle ]]; then
    tarball=$(ls -t build/kiwi-offload-*.tar.gz | head -1)
    say "done"
    echo "Beagle release: $tarball"
    echo "  copy it to the Kiwi, then: tar xzf $(basename "$tarball") && sudo ./$(basename "$tarball" .tar.gz)/tools/install.sh"
    if [[ $what == all ]]; then echo "HPSDR bridge:   build/host/ (see host/hpsdr/README.md)"; fi
fi
