#!/usr/bin/env bash
# install.sh: set up a KiwiSDR's BeagleBone (Debian 11), a FlyDog SDR's Raspberry Pi (Raspberry Pi OS 11, 32-bit) or a
# Web-888 (Debian 11 or later, armhf) to run kiwi-offload.
# Run on the board as root from an unpacked release (make dist) or a checkout with the ARM artifacts in build/:
#   sudo ./tools/install.sh [--dir /home/debian/ko] [--user debian] [--no-start] [--keep-logs] [--dry-run]   (FlyDog: pi, /home/pi/ko)
# Idempotent: files are only replaced when their content differs, an existing kiwi-offload.conf is never replaced (only
# an empty [kweb] admin_password is filled in, with a random one), and a re-run with nothing to change leaves a running
# kiwi-offload alone. What it does (on a KiwiSDR's Beagle; a FlyDog: below):
#   1. stops and disables the stock KiwiSDR server (kiwid.service; not uninstalled: systemctl enable --now kiwid undoes it)
#   2. packages: chrony (replaces systemd-timesyncd), and to build kodma: linux-headers-$(uname -r), make, gcc
#   3. <dir>: kbridge, kweb, kweb-www/, kiwi-offload.sh, the FPGA image + eCPU code, kmod/ (kodma source), and
#      kiwi-offload.conf from config/kiwi-offload.conf.example only if there is none
#   4. PRU firmware in /lib/firmware (kiwi-offload-pru0.elf, kiwi-offload-pru1.elf, kiwi-offload-lanes0.elf)
#   5. kodma (DDR rings): built here against the running kernel, /lib/modules/<kernel>/extra/kodma.ko, loaded at boot
#      through /etc/modules-load.d/kodma.conf. After a kernel update: re-run this script (it rebuilds the module).
#   6. chrony: config/chrony-kiwi-offload.conf as /etc/chrony/conf.d/kiwi-offload.conf (GPS time from kbridge; NTP for
#      the RFC 1918 ranges and 169.254; a Web-888 also gets time.cloudflare.com for when it has no GPS: other networks go in a site file such as /etc/chrony/conf.d/local.conf, left alone here)
#   6b. logs in RAM, none on the eMMC (unless --keep-logs): the systemd journal volatile (/run, capped 16 MB:
#      /etc/systemd/journald.conf.d/kiwi-offload.conf), rsyslog disabled (it copied every line to /var/log). kbridge's and
#      kweb's own logs are in /run/kiwi-offload, capped by them (4 MB / 1 MB). Logs then go at each reboot.
#   6c. the local network: when avahi-daemon is installed, config/avahi-kiwi-offload.service as
#      /etc/avahi/services/kiwi-offload.service (DNS-SD _kiwi-offload._tcp on kbridge's port 9073, TXT version and the
#      kweb port), so host programs (hl2trx among them) find the box without its address. Not installed otherwise.
#   6d. the login message: config/motd-kiwi-offload as /etc/update-motd.d/50-kiwi-offload (the web and admin pages, the
#      admin password, the settings file, how to restart and update)
#   7. systemd: kiwi-offload.target with kiwi-offload-kbridge.service (root) and kiwi-offload-kweb.service (the kweb
#      user), each restarted on failure; enabled at boot and (re)started unless --no-start. The hardware watchdog:
#      /etc/systemd/system.conf.d/kiwi-offload-watchdog.conf (RuntimeWatchdogSec=30).
# The board is found as kbridge finds it (/proc/device-tree): a Raspberry Pi is a FlyDog, a Zynq-7000 a Web-888, anything
# else a Beagle.
# On a FlyDog the defaults are --user pi (or the user who ran sudo) and --dir /home/<user>/ko, and what differs is:
#   - no PRU firmware, no kodma (nor kernel headers, make, gcc), no config-pin: the stream is read through spidev
#   - the FlyDog's FPGA image (kiwi-offload-flydog.bit), named in [kbridge] bitstream (filled in when unset, or when it
#     names a KiwiSDR image; any other image is left as configured)
#   - SPI: 64 KB spidev transfers: options spidev bufsiz=65536 in /etc/modprobe.d/kiwi-offload-spidev.conf, applied
#     at once by reloading spidev (kbridge stopped). Fallback (spidev built in, or the reload fails): spidev.bufsiz=65536
#     on the kernel command line (/boot/cmdline.txt; its first version kept as cmdline.txt.bak-kiwi-offload). And
#     dtparam=spi=on in /boot/config.txt if the SPI devices are missing. Boot settings take effect at the next boot:
#     the summary says when a reboot is needed (never rebooted from here)
#   - the GPS 1 PPS: GPIO 23 through the pps-gpio overlay, loaded at run time with dtoverlay (kiwi-offload-pps.service)
#   - the hardware watchdog at 15 s (the Pi's longest)
#   - the HPSDR bridge (host/hpsdr) as /usr/local/bin/kiwi-hpsdr-bridge with kiwi-offload-hpsdr.service (--kiwi
#     127.0.0.1; options in /etc/default/kiwi-offload-hpsdr), installed but neither enabled nor started:
#     systemctl enable --now kiwi-offload-hpsdr. Never on a Beagle (no CPU to spare there).
# On a Web-888 (a Debian system on its SD card; nothing of the official Web-888 software is used) what differs is:
#   - no PRU firmware, eCPU or SPI; w8ring (the FPGA's DMA rings) instead of kodma, built here the same way when the
#     kernel has headers, else the one that came with the kernel
#   - its two FPGA images, the whole band with 8 receivers and 14 receivers alone: [kbridge] mode chooses
#   - GPS: kbridge reads the module's serial port itself (gpsd is disabled: it would hold the port) and times its pulse
#     in the FPGA, to ~5 ns: chrony needs no PPS device, its GPS refclock is that precise already
set -euo pipefail
SRC="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"     # release or checkout root (same layout)

KO_DIR=
KO_USER=
DRY=0
START=1
KEEP_LOGS=0
usage() { sed -n '2,5p' "$0" | sed 's/^# \{0,1\}//'; exit "${1:-0}"; }
while [[ $# -gt 0 ]]; do
    case "$1" in
        --dir) KO_DIR=${2:?--dir needs a directory}; shift ;;
        --user) KO_USER=${2:?--user needs a user name}; shift ;;
        --no-start) START=0 ;;
        --keep-logs) KEEP_LOGS=1 ;;
        -n|--dry-run) DRY=1 ;;
        -h|--help) usage 0 ;;
        *) echo "unknown option: $1" >&2; usage 2 ;;
    esac
    shift
done
# the board, as kbridge decides it (bridge/kbridge.c plat_init): a Raspberry Pi is a FlyDog, a Zynq a Web-888, anything
# else a Beagle
MODEL=$(tr -d '\0' 2>/dev/null < /proc/device-tree/model || true)
if [[ $MODEL == *"Raspberry Pi"* ]]; then
    BOARD=rpi; BOARD_NAME="FlyDog (Raspberry Pi)"; HOSTNAME_HINT="<flydog>"; FLASH="SD card"
    # (Raspberry Pi OS 11's own user is pi; images made without one have the user who runs sudo)
    if [[ -z $KO_USER ]]; then
        if id pi >/dev/null 2>&1; then KO_USER=pi
        elif [[ -n ${SUDO_USER:-} && ${SUDO_USER:-} != root ]]; then KO_USER=$SUDO_USER
        else KO_USER=pi; fi
    fi
    KO_DIR=${KO_DIR:-/home/$KO_USER/ko}
elif [[ -z $MODEL || $MODEL == *888* ]] && tr '\0' '\n' 2>/dev/null < /proc/device-tree/compatible | grep -qx 'xlnx,zynq-7000'; then
    BOARD=web888; BOARD_NAME="Web-888"; HOSTNAME_HINT="<web-888>"; FLASH="SD card"
    if [[ -z $KO_USER ]]; then
        if [[ -n ${SUDO_USER:-} && ${SUDO_USER:-} != root ]]; then KO_USER=$SUDO_USER; else KO_USER=debian; fi
    fi
    KO_DIR=${KO_DIR:-/home/$KO_USER/ko}
else
    BOARD=beagle; BOARD_NAME="KiwiSDR (BeagleBone)"; HOSTNAME_HINT="<beagle>"; FLASH="eMMC"
    KO_USER=${KO_USER:-debian}
    KO_DIR=${KO_DIR:-/home/debian/ko}
fi
KO_DIR=${KO_DIR%/}
CONF="$KO_DIR/kiwi-offload.conf"
KVER=$(uname -r)
UNIT=kiwi-offload.target
UNITS=(kiwi-offload.target kiwi-offload-kbridge.service kiwi-offload-kweb.service)

# ---- output and bookkeeping: every change goes through run/put and is listed in the summary
CHANGES=(); WARNINGS=(); NOTES=(); REBOOT=()     # (REBOOT: boot settings a FlyDog needs that take effect at the next boot)
say()  { printf '\n== %s\n' "$*"; }
info() { printf '   %s\n' "$*"; }
act()  { CHANGES+=("$*"); printf '   %s%s\n' "$( ((DRY)) && echo 'would: ' )" "$*"; }
warn() { WARNINGS+=("$*"); printf '   WARNING: %s\n' "$*"; }
die()  { printf 'install.sh: %s\n' "$*" >&2; exit 1; }
# run a command that changes the system (only printed with --dry-run)
run()  { if ((DRY)); then printf '   [dry-run] %s\n' "$*"; else "$@"; fi; }

TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT

# ---- stop kiwi-offload before replacing anything it uses (only once, and only if something actually changes)
STOPPED=0
ensure_stopped() {
    ((STOPPED)) && return 0
    STOPPED=1
    if systemctl is-active --quiet "$UNIT" 2>/dev/null || systemctl is-active --quiet kiwi-offload.service 2>/dev/null; then
        act "stop $UNIT (started again at the end)"
        run systemctl stop "$UNIT" kiwi-offload-kbridge.service kiwi-offload-kweb.service
        run systemctl stop kiwi-offload.service 2>/dev/null || true
    elif pgrep -x kbridge >/dev/null || pgrep -x kweb >/dev/null; then
        act "stop kbridge/kweb started by hand (kiwi-offload.sh stop)"
        run sh "$SRC/tools/kiwi-offload.sh" stop >/dev/null
    fi
}

# put SRC DST MODE OWNER [keep-running]: install SRC as DST if the content differs (atomically: copy + rename, so a
# running binary is never written into). Sets PUT_CHANGED=1/0. Mode and owner are corrected even when unchanged.
PUT_CHANGED=0
put() {
    local src=$1 dst=$2 mode=$3 owner=$4 keep=${5:-}
    if [[ -f $dst ]] && cmp -s "$src" "$dst"; then
        PUT_CHANGED=0
        ((DRY)) || { chmod "$mode" "$dst"; chown "$owner" "$dst"; }
        return 0
    fi
    PUT_CHANGED=1
    [[ $keep == keep-running ]] || ensure_stopped
    act "$( [[ -e $dst ]] && echo update || echo install ) $dst"
    ((DRY)) && return 0
    mkdir -p "$(dirname "$dst")"
    cp "$src" "$dst.ko-new"
    chmod "$mode" "$dst.ko-new"; chown "$owner" "$dst.ko-new"
    mv -f "$dst.ko-new" "$dst"
}

# ELF machine of a file (40 = ARM, 144 = TI PRU): catches an x86 build copied over by mistake
elf_machine() { od -An -tu2 -j18 -N2 "$1" 2>/dev/null | tr -d ' '; }
pkg_installed() { dpkg-query -W -f='${Status}' "$1" 2>/dev/null | grep -q 'install ok installed'; }

# ==== 0. checks
say "checks"
VERSION=$(cat "$SRC/VERSION" 2>/dev/null || git -C "$SRC" describe --always --dirty 2>/dev/null || echo unknown)
info "source $SRC (version $VERSION), board $BOARD_NAME, install dir $KO_DIR, kweb user $KO_USER, kernel $KVER"
((DRY)) && info "dry run: nothing is changed"
# not root / not one of the boards is fatal, except for a dry run (to read what it would do anywhere)
chk() { if ((DRY)); then warn "$1 (ignored for --dry-run)"; else die "$1"; fi; }
[[ $EUID -eq 0 ]] || chk "must run as root (sudo $0)"
OS_ID=$(. /etc/os-release 2>/dev/null && echo "${ID:-}"); OS_VER=$(. /etc/os-release 2>/dev/null && echo "${VERSION_ID:-}")
OS_NAME=$(. /etc/os-release 2>/dev/null && echo "${PRETTY_NAME:-}")
if [[ $BOARD == beagle ]]; then
    [[ $(uname -m) == armv7* ]] || chk "not an ARMv7 machine ($(uname -m)): run this on the Kiwi's BeagleBone"
    [[ $MODEL == *BeagleBone* ]] || chk "not a BeagleBone (device-tree model '${MODEL:-?}')"
    # Debian 11 only (kodma, the PRUs and the device tree are built and tested for it): anything else stops here, before
    # anything is changed
    if [[ $OS_ID != debian || $OS_VER != 11 ]]; then
        chk "kiwi-offload needs Debian 11 (bullseye), and this Beagle runs ${OS_NAME:-an unknown system} ($(cat /etc/debian_version 2>/dev/null || echo ?)).
   Nothing has been changed. Upgrade the Beagle to Debian 11 first with the official KiwiSDR process:
   https://forum.kiwisdr.com/index.php?p=/discussion/3096/debian-11-upgrade-for-kiwis-using-beaglebone-green-black/p1
   then run this again."
    fi
elif [[ $BOARD == web888 ]]; then
    DPKG_ARCH=$(dpkg --print-architecture 2>/dev/null || echo unknown)
    if [[ $OS_ID != debian || ! $OS_VER =~ ^[0-9]+$ || $OS_VER -lt 11 || $DPKG_ARCH != armhf || $(uname -m) != armv7* ]]; then
        chk "kiwi-offload on a Web-888 needs Debian 11 or later, armhf, and this one runs ${OS_NAME:-an unknown system}
   ($DPKG_ARCH, kernel $(uname -m)). Nothing has been changed."
    fi
else
    # a FlyDog: Raspberry Pi OS 11 (bullseye), 32-bit (armhf, its 32-bit kernel), as kiwi-offload is tested on it
    # (ID raspbian; Debian's ID for the arm64 edition, refused by the architecture). Anything else stops here.
    DPKG_ARCH=$(dpkg --print-architecture 2>/dev/null || echo unknown)
    if [[ ( $OS_ID != raspbian && $OS_ID != debian ) || $OS_VER != 11 || $DPKG_ARCH != armhf || $(uname -m) != armv7* ]]; then
        chk "kiwi-offload on a FlyDog needs Raspberry Pi OS 11 (bullseye), 32-bit (armhf, kernel armv7l), and this Pi
   runs ${OS_NAME:-an unknown system} ($DPKG_ARCH, kernel $(uname -m)). Nothing has been changed.
   It is built and tested for that system only (FlyDog's own image is Raspbian 11)."
    fi
fi
id "$KO_USER" >/dev/null 2>&1 || chk "user $KO_USER does not exist (--user)"
KO_GROUP=$(id -gn "$KO_USER" 2>/dev/null || echo "$KO_USER")

# everything we install, at its path in the release / checkout (make dist gathers exactly these)
BIN_KBRIDGE=build/arm/kbridge
BIN_KWEB=build/arm/kweb/kweb
BIN_KCTL=build/arm/kiwi-offload                          # the `kiwi-offload` command (bridge/kctl.c)
PRU_FW=("build/pru/kpru.elf:kiwi-offload-pru0.elf" "build/pru/kpru1.elf:kiwi-offload-pru1.elf"
        "build/pru/klanes.elf:kiwi-offload-lanes0.elf")    # bridge/kbridge.c rproc_fw() names
AOUT=upstream/bitstreams/KiwiSDR.rx8.wf3.aout
need=("$BIN_KBRIDGE" "$BIN_KWEB" "$BIN_KCTL" "$AOUT" tools/kiwi-offload.sh kweb/www/index.html kweb/www/opus-decoder.min.js config/kiwi-offload.conf.example
      config/chrony-kiwi-offload.conf "${UNITS[@]/#/config/}" config/journald-kiwi-offload.conf config/avahi-kiwi-offload.service
      config/motd-kiwi-offload)
if [[ $BOARD == beagle ]]; then
    BITSTREAM=firmware/kiwi-offload.bit
    WATCHDOG_CONF=config/watchdog-kiwi-offload.conf
    KMOD=kodma KMOD_SRC=kmod KMOD_FILES=(kodma.c Makefile)
    PPS_UNIT=config/kiwi-offload-pps.service
    need+=("${PRU_FW[@]%%:*}" "$BITSTREAM" kmod/kodma.c kmod/Makefile "$WATCHDOG_CONF" "$PPS_UNIT" config/kiwi-offload-pps.dts)
elif [[ $BOARD == web888 ]]; then
    BITSTREAM=firmware/kiwi-offload-web888.bit     # (gateware/web888: the whole band and 8 receivers)
    BITSTREAM2=firmware/kiwi-offload-web888-slices.bit  # (14 receivers, no whole band: [kbridge] mode = slices)
    WATCHDOG_CONF=config/watchdog-kiwi-offload.conf
    KMOD=w8ring KMOD_SRC=bridge/w8ring KMOD_FILES=(w8ring.c Kbuild Makefile)
    need+=("$BITSTREAM" "$BITSTREAM2" "${KMOD_FILES[@]/#/$KMOD_SRC/}" "$WATCHDOG_CONF")
else
    BITSTREAM=firmware/kiwi-offload-flydog.bit     # (gateware built with --flydog: 16-bit 125 MHz ADC, PPS on EWP)
    WATCHDOG_CONF=config/watchdog-kiwi-offload-rpi.conf
    PPS_UNIT=config/kiwi-offload-pps-rpi.service
    BIN_HPSDR=build/arm/kiwi-hpsdr-bridge_$DPKG_ARCH   # (make hpsdr-pi: static, for the OS's architecture)
    need+=("$BITSTREAM" "$WATCHDOG_CONF" "$PPS_UNIT" "$BIN_HPSDR" config/kiwi-offload-hpsdr.service
           config/kiwi-offload-hpsdr.default)
fi
KMOD=${KMOD:-} PPS_UNIT=${PPS_UNIT:-} BITSTREAM2=${BITSTREAM2:-}
missing=()
for f in "${need[@]}"; do [[ -f $SRC/$f ]] || missing+=("$f"); done
((${#missing[@]} == 0)) || die "missing in $SRC: ${missing[*]} (install the built release with tools/setup.sh, or build with 'make dist' and copy it over)"
for b in "$BIN_KBRIDGE" "$BIN_KWEB" ${BIN_HPSDR:+"$BIN_HPSDR"}; do
    [[ $(elf_machine "$SRC/$b") == 40 ]] || die "$b is not an ARM binary (cross-build it: make bridge; make -C kweb; make hpsdr-pi)"
done
if [[ $BOARD == beagle ]]; then
    for p in "${PRU_FW[@]%%:*}"; do
        [[ $(elf_machine "$SRC/$p") == 144 ]] || die "$p is not a PRU ELF (make pru)"
    done

    # what kbridge needs from the stock Kiwi image (nothing to install: warn only)
    command -v config-pin >/dev/null || warn "config-pin not found: kbridge uses it for the SPI and PRU pins (bb-cape-overlays)"
    grep -qs '^enable_uboot_cape_universal=1' /boot/uEnv.txt \
        || warn "/boot/uEnv.txt has no enable_uboot_cape_universal=1: config-pin needs cape-universal"
    for r in 1 2; do
        [[ -e /sys/class/remoteproc/remoteproc$r ]] || warn "no /sys/class/remoteproc/remoteproc$r (PRU remoteproc): PRU mode will fail"
    done
elif [[ $BOARD == rpi ]]; then
    # (the SPI devices and the kernel command line: step 5)
    command -v dtoverlay >/dev/null \
        || warn "no dtoverlay command (Raspberry Pi OS's raspberrypi-userland): kiwi-offload-pps.service can't load pps-gpio, chrony uses GPS time alone"
fi

# ==== 1. the stock KiwiSDR server must not run (disabled, not removed)
say "stock kiwid"
if systemctl cat kiwid.service >/dev/null 2>&1; then
    if systemctl is-enabled --quiet kiwid 2>/dev/null || systemctl is-active --quiet kiwid 2>/dev/null; then
        act "systemctl disable --now kiwid (undo: systemctl enable --now kiwid)"
        run systemctl disable --now kiwid
        run systemctl reset-failed kiwid 2>/dev/null || true     # kiwid exits non-zero on SIGTERM: harmless
    else
        info "kiwid already disabled and stopped"
    fi
else
    info "no kiwid.service on this system"
fi

# ==== 2. packages
say "packages"
KDIR=/lib/modules/$KVER/build
pkgs=()
CHRONY_NEW=0
pkg_installed chrony || { pkgs+=(chrony); CHRONY_NEW=1; }
if [[ $BOARD == beagle ]]; then        # (kodma, built here: a FlyDog has none)
    [[ -d $KDIR ]] || pkgs+=("linux-headers-$KVER")
    command -v make >/dev/null || pkgs+=(make)
    command -v gcc >/dev/null || pkgs+=(gcc)
fi
# (the Web-888's w8ring: built here only where the kernel has its headers; a card's own kernel comes with the module)
KMOD_BUILD=1
if [[ $BOARD == web888 ]]; then
    if [[ -d $KDIR ]]; then
        command -v make >/dev/null || pkgs+=(make)
        command -v gcc >/dev/null || pkgs+=(gcc)
    elif modinfo -k "$KVER" w8ring >/dev/null 2>&1; then KMOD_BUILD=0
    else chk "no w8ring module for the kernel $KVER, and no headers to build it ($KDIR)"; fi
fi
if ((${#pkgs[@]})); then
    act "apt-get install ${pkgs[*]}$( ((CHRONY_NEW)) && echo ' (chrony replaces systemd-timesyncd)' )"
    # (on the Kiwi the bullseye-security mirror 404s for armhf: an incomplete update is not fatal)
    run apt-get update -q || warn "apt-get update reported errors (continuing with the package lists there are)"
    run env DEBIAN_FRONTEND=noninteractive apt-get install -y -q -o Dpkg::Options::=--force-confold "${pkgs[@]}" \
        || die "could not install ${pkgs[*]}$( [[ $BOARD == beagle ]] && echo " (kodma needs linux-headers-$KVER for the running kernel)" )"
elif [[ $BOARD == beagle ]]; then
    info "chrony, linux-headers-$KVER, make, gcc: present"
else
    info "chrony: present"
fi

# ==== 3. the install directory
say "install directory $KO_DIR"
if [[ ! -d $KO_DIR ]]; then
    act "create $KO_DIR (owner $KO_USER)"
    run install -d -o "$KO_USER" -g "$KO_GROUP" -m 0755 "$KO_DIR"
fi
# owned by the kweb user: kweb's admin page saves kiwi-offload.conf there (write + rename), kbridge (root) writes
# gps_last_fix there
OWN="$KO_USER:$KO_GROUP"
CMD_LINK=/usr/local/bin/kiwi-offload                      # so that the command is found from anywhere
put "$SRC/$BIN_KBRIDGE"          "$KO_DIR/kbridge"              0755 "$OWN"
put "$SRC/$BIN_KWEB"             "$KO_DIR/kweb"                 0755 "$OWN"
put "$SRC/tools/kiwi-offload.sh" "$KO_DIR/kiwi-offload.sh"      0755 "$OWN"
put "$SRC/$BIN_KCTL"             "$KO_DIR/kiwi-offload"         0755 "$OWN" keep-running
if [[ -e $CMD_LINK && ! -L $CMD_LINK ]]; then
    warn "$CMD_LINK is another program: left alone (use $KO_DIR/kiwi-offload)"
elif [[ $(readlink "$CMD_LINK" 2>/dev/null) != "$KO_DIR/kiwi-offload" ]]; then
    act "link $CMD_LINK -> $KO_DIR/kiwi-offload"
    run mkdir -p "${CMD_LINK%/*}"; run ln -sfn "$KO_DIR/kiwi-offload" "$CMD_LINK"
fi
put "$SRC/$BITSTREAM"            "$KO_DIR/$(basename "$BITSTREAM")" 0644 "$OWN"
if [[ -n $BITSTREAM2 ]]; then put "$SRC/$BITSTREAM2" "$KO_DIR/$(basename "$BITSTREAM2")" 0644 "$OWN"; fi
[[ $BOARD == web888 ]] || put "$SRC/$AOUT" "$KO_DIR/$(basename "$AOUT")" 0644 "$OWN"        # (no eCPU there)
if [[ $BOARD == beagle ]]; then          # (the GPS 1 PPS input's overlay; a FlyDog uses the Pi's own pps-gpio)
    put "$SRC/config/kiwi-offload-pps.dts" "$KO_DIR/kiwi-offload-pps.dts" 0644 "$OWN"
fi
# the web page ([kweb] www = kweb-www, relative to the install directory). Files no longer in the release are left.
while IFS= read -r -d '' f; do
    rel=${f#"$SRC/kweb/www/"}
    [[ -d $KO_DIR/kweb-www/$(dirname "$rel") ]] || run install -d -o "$KO_USER" -g "$KO_GROUP" "$KO_DIR/kweb-www/$(dirname "$rel")"
    put "$f" "$KO_DIR/kweb-www/$rel" 0644 "$OWN"
done < <(find "$SRC/kweb/www" -type f -print0)
# the kernel module's source, so it can be rebuilt here (step 5; also by hand: make -C $KO_DIR/kmod)
if [[ -n $KMOD ]]; then
    [[ -d $KO_DIR/kmod ]] || run install -d -o "$KO_USER" -g "$KO_GROUP" "$KO_DIR/kmod"
    for f in "${KMOD_FILES[@]}"; do put "$SRC/$KMOD_SRC/$f" "$KO_DIR/kmod/$f" 0644 "$OWN" keep-running; done
fi
echo "$VERSION" > "$TMP/VERSION"
put "$TMP/VERSION" "$KO_DIR/VERSION" 0644 "$OWN" keep-running
# the configuration: never overwritten (kweb's admin page and the owner edit it). A new one on a FlyDog has the
# example's [host] slices commented out: they are the KiwiSDR's (rates for its 66.67 MHz ADC, ~85 Mbit/s over SPI and
# the PRU lanes), ~150 Mbit/s at the FlyDog's 125 MHz on its one SPI link (52 Mbit/s budget): every host client would overflow.
# And its listener limits are the FlyDog's: the example's are sized for the Beagle's one core, while a FlyDog's 13 receivers
# and its link run out first (2026-12-01: 12 listeners each on their own receiver with a zoomed waterfall at 18 % of the
# Pi's CPU; 64 on one band); kweb's CPU guard still refuses what would not fit
EXAMPLE=$SRC/config/kiwi-offload.conf.example
if [[ $BOARD == rpi ]]; then
    awk '/^\[/ { sec = $0 }
         sec == "[host]" && /^slices[ \t]*=/ {
             if (!n++) print "# (tools/install.sh, a FlyDog: the KiwiSDR example slices below are too much for its SPI link; set your own)"
             print "; " $0; next }
         sec == "[kweb]" && /^max_users[ \t]*=/ { print "max_users = 30             ; web listeners at once (a FlyDog: tools/install.sh; the KiwiSDR example has 10)"; next }
         sec == "[kweb]" && /^vfo_max[ \t]*=/   { print "vfo_max = 60               ; VFOs across all listeners (a FlyDog: tools/install.sh; the KiwiSDR example has 20)"; next }
         sec == "[kweb]" && /^own_max[ \t]*=/   { print "own_max = 12               ; listeners on their own receiver (a FlyDog: tools/install.sh; the KiwiSDR example has 4)"; next }
         { print }' "$EXAMPLE" > "$TMP/kiwi-offload.conf.example"
    EXAMPLE=$TMP/kiwi-offload.conf.example
elif [[ $BOARD == web888 ]]; then      # (the same reasons: no KiwiSDR slices, and limits for two cores and 8 or 14 receivers)
    awk '/^\[/ { sec = $0 }
         sec == "[host]" && /^slices[ \t]*=/ {
             if (!n++) print "# (tools/install.sh, a Web-888: the example slices below are the KiwiSDR\047s, rates for its ADC clock; set your own)"
             print "; " $0; next }
         sec == "[kweb]" && /^max_users[ \t]*=/ { print "max_users = 30             ; web listeners at once (a Web-888: tools/install.sh; the KiwiSDR example has 10)"; next }
         sec == "[kweb]" && /^vfo_max[ \t]*=/   { print "vfo_max = 60               ; VFOs across all listeners (a Web-888: tools/install.sh; the KiwiSDR example has 20)"; next }
         sec == "[kweb]" && /^own_max[ \t]*=/   { print "own_max = 14               ; listeners on their own receiver (a Web-888: tools/install.sh; the KiwiSDR example has 4)"; next }
         { print }' "$EXAMPLE" > "$TMP/kiwi-offload.conf.example"
    EXAMPLE=$TMP/kiwi-offload.conf.example
fi
if [[ -e $CONF ]]; then
    info "kept the existing $CONF"
else
    put "$EXAMPLE" "$CONF" 0640 "$OWN"
    NOTES+=("new $CONF from the example: review it ([host] slices, [pool], [kweb] passwords), then systemctl restart $UNIT")
fi
# the FPGA image has one name in every release: kiwi-offload.bit, which kbridge loads unless [kbridge] bitstream names
# another. A configuration that still names an earlier release's versioned image (stream_v<N>…lanes.bit) would keep
# loading that old file, so that one line is commented out (once; the file before it is kept as
# kiwi-offload.conf.bak-<version>). Any other image is left as configured. (A FlyDog's image: after kconf_fill, below.)
if [[ $BOARD == beagle && -r $CONF ]]; then
    bit_conf=$(sed -n '/^\[kbridge\]/,/^\[/{s/^[[:space:]]*bitstream[[:space:]]*=[[:space:]]*\([^;#[:space:]]*\).*/\1/p}' "$CONF" | head -1)
    if [[ $bit_conf =~ ^stream_v[0-9][A-Za-z0-9_]*lanes\.bit$ ]]; then
        act "$CONF: bitstream = $bit_conf commented out: kbridge loads the release's image, kiwi-offload.bit (before: $CONF.bak-$VERSION)"
        sed '/^\[kbridge\]/,/^\[/{s/^\([[:space:]]*bitstream[[:space:]]*=.*\)$/; \1   ; (install.sh: the release image kiwi-offload.bit is the default)/}' \
            "$CONF" > "$TMP/kiwi-offload.conf"
        run cp -p "$CONF" "$CONF.bak-$VERSION"
        put "$TMP/kiwi-offload.conf" "$CONF" "$(stat -c %a "$CONF")" "$OWN"
    elif [[ -n $bit_conf && $bit_conf != kiwi-offload.bit ]]; then
        warn "$CONF: bitstream = $bit_conf, not the release's image kiwi-offload.bit (remove the line to load that)"
    fi
fi
# the admin page (/admin.html) is off while [kweb] admin_password is empty, so a configuration without one (a new one,
# or an existing one where it is absent, commented out or empty) gets a random password, shown in the summary once. One
# that is set is never changed. 16 characters from a-z 2-9 without 0 o 1 l i (31 symbols, ~79 bits) in fours with
# dashes: nothing bridge/kconf.h cuts or trims (# ; = blanks), nothing to misread. Written without stopping kbridge: only
# kweb reads it, restarted for it at the end if nothing else restarts it.
# kconf_val SECTION KEY FILE: the value kweb reads, parsed as bridge/kconf.h does ('#' or ';' to the end of the line is
# a comment, key and value trimmed, the last one wins)
kconf_val() {
    awk -v want="$1" -v key="$2" '
        function trim(s) { gsub(/^[ \t\r\f\v]+|[ \t\r\f\v]+$/, "", s); return s }
        { l = $0; sub(/[#;].*/, "", l); l = trim(l) }
        l == "" { next }
        substr(l, 1, 1) == "[" { r = index(l, "]"); if (r) sec = trim(substr(l, 2, r - 2)); next }
        (e = index(l, "=")) && sec == want && trim(substr(l, 1, e - 1)) == key { v = trim(substr(l, e + 1)) }
        END { printf "%s", v }' "$3"
}
# kconf_fill SECTION KEY VALUE FILE (to stdout): "KEY = VALUE" in [SECTION], whose KEY is empty or absent. It replaces
# the section's last "KEY =" line, else its first commented-out "# KEY =" line, else goes in after the section's header
# (a new section at the end if there is none). A trailing comment stays in its column; every other line is unchanged.
# (VALUE goes to awk in the environment: not on its command line, where ps shows it)
kconf_fill() {
    KCONF_VAL=$3 awk -v want="$1" -v key="$2" '
        BEGIN { val = ENVIRON["KCONF_VAL"] }
        function trim(s) { gsub(/^[ \t\r\f\v]+|[ \t\r\f\v]+$/, "", s); return s }
        function line(raw,   eq, m, nl, pad) {
            nl = key " = " val; eq = index(raw, "="); m = match(substr(raw, eq + 1), /[#;]/)
            if (!eq || !m) return nl
            pad = eq + m - 1 - length(nl); if (pad < 1) pad = 1
            while (pad-- > 0) nl = nl " "
            return nl substr(raw, eq + m)
        }
        NR == FNR {
            l = $0; sub(/[#;].*/, "", l); l = trim(l)
            if (substr(l, 1, 1) == "[") { r = index(l, "]"); if (r) { sec = trim(substr(l, 2, r - 2)); if (sec == want && !hdr) hdr = FNR } }
            else if ((e = index(l, "=")) && sec == want && trim(substr(l, 1, e - 1)) == key) set = FNR
            else if (l == "" && sec == want && !com && $0 ~ "^[ \t]*[#;][ \t]*" key "[ \t]*=") com = FNR
            next
        }
        FNR == (set ? set : com) { print line($0); next }
        { print }
        !set && !com && FNR == hdr { print key " = " val }
        END { if (!set && !com && !hdr) { print ""; print "[" want "]"; print key " = " val } }' "$4" "$4"
}
# v27: kbridge reads the DDC count from the FPGA image (14 on a KiwiSDR's v27 image, 13 on a FlyDog's and older ones);
# [kbridge] nddc only lowers it. "nddc = 13" (every earlier example) would hold a 14-DDC image to 13, so that one line is
# commented out (once; the file before it is kept as kiwi-offload.conf.bak-<version>). Any other value is left.
if [[ -r $CONF && $(kconf_val kbridge nddc "$CONF") == 13 ]]; then
    act "$CONF: [kbridge] nddc = 13 commented out: kbridge reads the DDC count from the FPGA image (before: $CONF.bak-$VERSION)"
    sed '/^\[kbridge\]/,/^\[/{s/^\([[:space:]]*nddc[[:space:]]*=.*\)$/; \1   ; (install.sh: the count comes from the FPGA image)/}' \
        "$CONF" > "$TMP/kiwi-offload.conf"
    run cp -p "$CONF" "$CONF.bak-$VERSION"
    put "$TMP/kiwi-offload.conf" "$CONF" "$(stat -c %a "$CONF")" "$OWN"
fi
ADMIN_PW=; ADMIN_PW_NEW=0
conf_in=$CONF; [[ -e $CONF ]] || conf_in=$EXAMPLE     # (a dry run: not copied yet)
if [[ -z $(kconf_val kweb admin_password "$conf_in") ]]; then
    a=abcdefghjkmnpqrstuvwxyz23456789; p=
    while ((${#p} < 16)); do p+=$(head -c 256 /dev/urandom | LC_ALL=C tr -dc "$a"); done
    ADMIN_PW="${p:0:4}-${p:4:4}-${p:8:4}-${p:12:4}"; ADMIN_PW_NEW=1
    act "$CONF: [kweb] admin_password set to a random one (the admin page; shown at the end)"
    kconf_fill kweb admin_password "$ADMIN_PW" "$conf_in" > "$TMP/kiwi-offload.conf"
    put "$TMP/kiwi-offload.conf" "$CONF" "$( [[ -e $CONF ]] && stat -c %a "$CONF" || echo 0640 )" "$OWN" keep-running
else
    ADMIN_PW=$(kconf_val kweb admin_password "$conf_in")
    info "the admin page's password: [kweb] admin_password in $CONF (kept; shown at the end)"
fi

# a FlyDog loads its own FPGA image, kiwi-offload-flydog.bit (kbridge's default, kiwi-offload.bit, is the KiwiSDR's):
# [kbridge] bitstream names it. Set when it is unset or names a KiwiSDR image (kiwi-offload.bit, an old stream_v<N>…
# lanes.bit: copied from a Kiwi), the file before it kept as kiwi-offload.conf.bak-<version>; any other image is left
# as configured. (Written before kiwi-offload starts: kbridge reads it when it loads the FPGA.)
if [[ $BOARD == rpi ]]; then
    FD_BIT=$(basename "$BITSTREAM")
    conf_in=$CONF; [[ -e $CONF ]] || conf_in=$EXAMPLE
    bit_conf=$(kconf_val kbridge bitstream "$conf_in")
    case $bit_conf in
        "$FD_BIT")
            info "[kbridge] bitstream = $FD_BIT (the FlyDog's image)" ;;
        ""|kiwi-offload.bit|stream_v*lanes.bit)
            act "$CONF: [kbridge] bitstream = $FD_BIT (the FlyDog's FPGA image${bit_conf:+; was $bit_conf, a KiwiSDR image: before in $CONF.bak-$VERSION})"
            [[ -n $bit_conf && -e $CONF ]] && run cp -p "$CONF" "$CONF.bak-$VERSION"
            kconf_fill kbridge bitstream "$FD_BIT" "$conf_in" > "$TMP/kiwi-offload.conf"
            put "$TMP/kiwi-offload.conf" "$CONF" "$( [[ -e $CONF ]] && stat -c %a "$CONF" || echo 0640 )" "$OWN" ;;
        *)
            warn "$CONF: bitstream = $bit_conf, not the FlyDog's image $FD_BIT (set bitstream = $FD_BIT to load that)" ;;
    esac
fi

if [[ $BOARD == beagle ]]; then
    # ==== 4. PRU firmware (kbridge hands these names to remoteproc)
    say "PRU firmware"
    for p in "${PRU_FW[@]}"; do
        put "$SRC/${p%%:*}" "/lib/firmware/${p##*:}" 0644 root:root
    done
fi

if [[ -n $KMOD ]]; then
    # ==== 5. the kernel module (kodma; a Web-888's w8ring): built against the running kernel, loaded at boot
    say "$KMOD module (kernel $KVER)"
    KO_INST=/lib/modules/$KVER/extra/$KMOD.ko
    KO_MOD_CHANGED=0
    if ((!KMOD_BUILD)); then
        info "$KMOD comes with this kernel"
    elif ((DRY)); then
        [[ -d $KDIR ]] || info "(kernel headers not installed yet: installed in step 2)"
        info "[dry-run] make -C $KO_DIR/kmod KDIR=$KDIR, then install as $KO_INST if the build differs"
    else
        [[ -d $KDIR ]] || die "no kernel headers in $KDIR (apt-get install linux-headers-$KVER)"
        # a module left from another kernel (the directory came from an earlier install): clean, so kbuild rebuilds it
        if [[ -f $KO_DIR/kmod/$KMOD.ko ]] && [[ $(modinfo -F vermagic "$KO_DIR/kmod/$KMOD.ko" 2>/dev/null) != "$KVER "* ]]; then
            make -s -C "$KO_DIR/kmod" KDIR="$KDIR" clean
        fi
        make -s -C "$KO_DIR/kmod" KDIR="$KDIR" || die "building $KMOD failed (headers for $KVER: $KDIR)"
        chown -R "$OWN" "$KO_DIR/kmod"
        put "$KO_DIR/kmod/$KMOD.ko" "$KO_INST" 0644 root:root
        KO_MOD_CHANGED=$PUT_CHANGED
    fi
    if ((KO_MOD_CHANGED)) || ! modinfo -k "$KVER" "$KMOD" >/dev/null 2>&1; then
        act "depmod -a $KVER"
        run depmod -a "$KVER"
    fi
    printf '%s\n' "$KMOD" > "$TMP/$KMOD.conf"
    put "$TMP/$KMOD.conf" "/etc/modules-load.d/$KMOD.conf" 0644 root:root keep-running
    # load it now; a new build replaces a loaded old one (kbridge must not hold its device: stopped first)
    if [[ -d /sys/module/$KMOD ]]; then
        if ((KO_MOD_CHANGED)); then
            ensure_stopped
            act "reload $KMOD (new build)"
            if ! { run rmmod "$KMOD" && run modprobe "$KMOD"; }; then
                warn "could not reload $KMOD (in use?): reboot to load the new module"
            fi
        else
            info "$KMOD loaded$( [[ $KMOD != kodma ]] || echo " ($(cat /sys/module/kodma/parameters/cached 2>/dev/null | sed 's/^1$/cached rings/;s/^0$/UNCACHED rings/'))" )"
        fi
    else
        act "modprobe $KMOD"
        run modprobe "$KMOD" || warn "modprobe $KMOD failed (dmesg): kbridge will not start$( [[ $KMOD == kodma ]] && echo ' with ddr = on' || true )"
    fi
fi

if [[ $BOARD == rpi ]]; then
    # ==== 4-5. a FlyDog: no PRUs, no kodma. The stream comes through spidev (/dev/spidev0.0: eCPU, 0.1: the stream
    # FIFO), in transfers of up to spidev's bufsiz: 4096 bytes by default, and the stream needs 64 KB ones for its full
    # throughput (below). Boot files changed here keep their first version as <file>.bak-kiwi-offload; what they set
    # takes effect at the next boot, which the summary asks for.
    say "SPI (spidev)"
    BOOTDIR=/boot; [[ -f /boot/firmware/cmdline.txt ]] && BOOTDIR=/boot/firmware     # (later Raspberry Pi OS releases)
    CMDLINE=$BOOTDIR/cmdline.txt
    BOOTCFG=$BOOTDIR/config.txt
    SPIDEV_BUF=65536
    # boot_put FILE NEW WHAT: replace a file in the boot partition (FAT: no owners or modes to set) with NEW, keeping
    # the very first version as FILE.bak-kiwi-offload (never overwritten later)
    boot_put() {
        act "$3"
        ((DRY)) && return 0
        [[ -e $1.bak-kiwi-offload ]] || cp "$1" "$1.bak-kiwi-offload"
        cp "$2" "$1.ko-new" && sync && mv -f "$1.ko-new" "$1" && sync
    }
    # dtparam=spi=on: only when the SPI devices are missing (FlyDog's own image has them on)
    SPI_OFF=0
    [[ -e /dev/spidev0.0 && -e /dev/spidev0.1 ]] || SPI_OFF=1
    if ((!SPI_OFF)); then
        info "/dev/spidev0.0, /dev/spidev0.1 present"
    elif [[ ! -f $BOOTCFG ]]; then
        warn "no /dev/spidev0.0 or 0.1, and no $BOOTCFG: turn SPI on (raspi-config, Interface Options), then reboot"
    elif grep -Eq '^[[:space:]]*dtparam=([^#]*,)?spi=on' "$BOOTCFG"; then
        REBOOT+=("SPI: $BOOTCFG has dtparam=spi=on, but there is no /dev/spidev0.0 / 0.1 yet")
    else
        { cat "$BOOTCFG"; printf '\n# kiwi-offload (tools/install.sh): the FPGA on SPI0 (spidev0.0, 0.1)\n[all]\ndtparam=spi=on\n'; } > "$TMP/config.txt"
        boot_put "$BOOTCFG" "$TMP/config.txt" "$BOOTCFG: dtparam=spi=on (SPI was off; the first version kept as $BOOTCFG.bak-kiwi-offload)"
        REBOOT+=("SPI turned on in $BOOTCFG (dtparam=spi=on)")
    fi
    # cmdline_bufsiz (the fallback: spidev built in, or not reloadable now): spidev.bufsiz=65536 on the kernel command
    # line, in effect from the next boot. cmdline.txt is ONE line; the parameter is added once, a different value
    # replaced (never a second one), the rest of the line left as it is; a reboot still pending is said on every run.
    cmdline_bufsiz() {
        if [[ ! -f $CMDLINE ]]; then
            warn "no $CMDLINE: add spidev.bufsiz=$SPIDEV_BUF to the kernel command line by hand (full stream throughput), then reboot"
        else
            line=$(head -n 1 "$CMDLINE" | tr -d '\r')
            vals=$(printf '%s\n' "$line" | tr -s ' \t' '\n' | sed -n 's/^spidev\.bufsiz=//p' | tr '\n' ' ')
            [[ $(sed -n '2,$p' "$CMDLINE" | tr -d ' \t\r\n') == "" ]] \
                || warn "$CMDLINE has more than one line: the kernel reads the first only (left as it is)"
            if [[ -z ${line//[[:space:]]/} ]]; then
                warn "$CMDLINE is empty: not touched (add spidev.bufsiz=$SPIDEV_BUF to the kernel command line by hand)"
            elif [[ $vals == "$SPIDEV_BUF " ]]; then
                info "$CMDLINE: spidev.bufsiz=$SPIDEV_BUF (ok)"
            else
                if [[ -z $vals ]]; then
                    new="${line%"${line##*[![:space:]]}"} spidev.bufsiz=$SPIDEV_BUF"
                    what="$CMDLINE: spidev.bufsiz=$SPIDEV_BUF added (64 KB SPI transfers"
                else
                    new=$(printf '%s\n' "$line" | awk -v w="spidev.bufsiz=$SPIDEV_BUF" '{ o = ""; d = 0
                        for (i = 1; i <= NF; i++) { t = $i; if (t ~ /^spidev\.bufsiz=/) { if (d) continue; t = w; d = 1 }
                                                    o = o (o == "" ? "" : " ") t }
                        print o }')
                    vals=${vals% }
                    what="$CMDLINE: spidev.bufsiz=${vals// /, } replaced by $SPIDEV_BUF (64 KB SPI transfers"
                fi
                { printf '%s\n' "$new"; sed -n '2,$p' "$CMDLINE"; } > "$TMP/cmdline.txt"
                boot_put "$CMDLINE" "$TMP/cmdline.txt" "$what; the first version kept as $CMDLINE.bak-kiwi-offload)"
                REBOOT+=("spidev.bufsiz=$SPIDEV_BUF on the kernel command line ($CMDLINE)")
            fi
        fi
        # what the running kernel has (kbridge uses it, whatever the command line says: 4096 until the reboot)
        run_buf=$(cat /sys/module/spidev/parameters/bufsiz 2>/dev/null || true)
        if [[ $run_buf == "$SPIDEV_BUF" ]]; then
            info "spidev bufsiz $run_buf in the running kernel (ok)"
        elif ((${#REBOOT[@]} == 0)) && [[ -f $CMDLINE ]]; then
            REBOOT+=("spidev.bufsiz: the running kernel still has ${run_buf:-no spidev loaded}, the command line $SPIDEV_BUF (not rebooted since it was added)")
        fi
    }
    # 64 KB transfers. spidev is a module on Raspberry Pi OS: its option goes in /etc/modprobe.d and is applied now by
    # reloading it (kbridge stopped first, kiwid already: nothing may hold /dev/spidev*), no reboot. Built into the
    # kernel, or the reload fails: the kernel command line (cmdline_bufsiz), and a reboot. (A spidev.bufsiz=65536
    # already on the command line, e.g. added by hand, is left there: harmless beside the option.)
    SPIDEV_CONF=/etc/modprobe.d/kiwi-offload-spidev.conf
    printf '# kiwi-offload (tools/install.sh): 64 KB spidev transfers for kbridge (the FPGA stream)\noptions spidev bufsiz=%s\n' \
        "$SPIDEV_BUF" > "$TMP/spidev.conf"
    put "$TMP/spidev.conf" "$SPIDEV_CONF" 0644 root:root keep-running
    run_buf=$(cat /sys/module/spidev/parameters/bufsiz 2>/dev/null || true)
    USE_CMDLINE=0
    if grep -qs '/spidev\.ko' "/lib/modules/$KVER/modules.builtin"; then
        info "spidev is built into kernel $KVER: its bufsiz comes from the kernel command line"
        USE_CMDLINE=1
    elif [[ $run_buf == "$SPIDEV_BUF" ]]; then
        info "spidev bufsiz $run_buf in the running kernel (ok)"
    elif ((SPI_OFF)); then
        info "spidev: no SPI yet; bufsiz $SPIDEV_BUF from $SPIDEV_CONF once SPI is on (next boot)"
    elif [[ -f $CMDLINE ]] && head -n 1 "$CMDLINE" | tr -s ' \t' '\n' | grep -qx "spidev\.bufsiz=$SPIDEV_BUF" \
         && systemctl is-active --quiet "$UNIT" 2>/dev/null; then
        # (the command line already has it, from an earlier run whose reload failed or by hand: the reboot it waits for
        # sets it; not reloaded here, which would restart a running kiwi-offload on every run until then)
        USE_CMDLINE=1
    else
        ensure_stopped      # (kbridge holds /dev/spidev0.x; started again at the end)
        if command -v fuser >/dev/null && fuser /dev/spidev* >/dev/null 2>&1; then
            warn "/dev/spidev* is still open (fuser -v /dev/spidev*): spidev not reloaded"
            USE_CMDLINE=1
        else
            act "reload spidev with bufsiz=$SPIDEV_BUF (was ${run_buf:-?})"
            if ! { run modprobe -r spidev && run modprobe spidev; }; then
                warn "could not reload spidev (in use?): the kernel command line instead"
                USE_CMDLINE=1
                [[ -d /sys/module/spidev ]] || run modprobe spidev || warn "spidev is not loaded: no SPI until a reboot"
            elif ((DRY)); then
                info "(if the reload fails: spidev.bufsiz=$SPIDEV_BUF on the kernel command line, and a reboot)"
            else
                for _ in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20; do    # (udev makes the nodes again)
                    [[ -e /dev/spidev0.0 && -e /dev/spidev0.1 ]] && break; sleep 0.1
                done
                run_buf=$(cat /sys/module/spidev/parameters/bufsiz 2>/dev/null || true)
                if [[ $run_buf == "$SPIDEV_BUF" ]]; then
                    info "spidev bufsiz $run_buf now: no reboot needed"
                else
                    warn "spidev reloaded, but its bufsiz is ${run_buf:-?}: the kernel command line instead"
                    USE_CMDLINE=1
                fi
            fi
        fi
    fi
    if ((USE_CMDLINE)); then cmdline_bufsiz; fi
fi

# ==== 6. chrony: GPS time from kbridge (NTP shared memory unit 0) and NTP for the local network
say "chrony"
# (a Web-888's GPS time comes from its pulse, timed in the FPGA: microseconds, not the Beagle's millisecond; no PPS device)
CHRONY_SED=(-e ''); [[ $BOARD == web888 ]] && CHRONY_SED=(-e 's/^refclock SHM 0 .*/refclock SHM 0 refid GPS poll 3 precision 1e-6 delay 1e-5/' \
    -e 's/^# shared memory unit 0, as (GPS UTC, system clock) at its clock snapshot.*/# shared memory unit 0, as (GPS UTC, system clock), from the GPS pulse timed in the FPGA: microseconds./' \
    -e '/^# through the PRU mailbox); no PPS\.$/d' \
    -e '$a\' -e '\n# without GPS (no antenna, or not yet): the time from the internet, if there is any. With GPS they only cross-check it\nserver time.cloudflare.com iburst')
sed "${CHRONY_SED[@]}" "$SRC/config/chrony-kiwi-offload.conf" > "$TMP/chrony-kiwi-offload.conf"
put "$TMP/chrony-kiwi-offload.conf" /etc/chrony/conf.d/kiwi-offload.conf 0644 root:root keep-running
CHRONY_CONF_CHANGED=$PUT_CHANGED
if [[ -f /etc/chrony/chrony.conf ]] && ! grep -Eq '^[[:space:]]*confdir[[:space:]]+/etc/chrony/conf.d' /etc/chrony/chrony.conf; then
    warn "/etc/chrony/chrony.conf does not read /etc/chrony/conf.d (add: confdir /etc/chrony/conf.d)"
fi
if ! systemctl is-enabled --quiet chrony 2>/dev/null; then
    act "systemctl enable chrony"
    run systemctl enable chrony
fi
if ((CHRONY_CONF_CHANGED || CHRONY_NEW)) || ! systemctl is-active --quiet chrony 2>/dev/null; then
    act "systemctl restart chrony"
    run systemctl restart chrony
else
    info "chrony configured and running"
fi

# (gpsd would hold the Web-888's GPS port and chrony's shared memory: kbridge reads the module itself)
if [[ $BOARD == web888 ]]; then
    for u in gpsd.socket gpsd.service; do
        if systemctl is-enabled --quiet "$u" 2>/dev/null || systemctl is-active --quiet "$u" 2>/dev/null; then
            act "systemctl disable --now $u (kbridge reads the GPS itself)"; run systemctl disable --now "$u"
        fi
    done
fi

# ==== 6b. logs in RAM: the journal volatile and capped, rsyslog off (the eMMC is the root filesystem: no log wear)
say "logs (RAM only)"
if ((KEEP_LOGS)); then
    info "--keep-logs: the journal and rsyslog left as they are"
else
    put "$SRC/config/journald-kiwi-offload.conf" /etc/systemd/journald.conf.d/kiwi-offload.conf 0644 root:root
    if ((PUT_CHANGED)); then
        act "systemctl restart systemd-journald (volatile: the journal in /run, capped 16 MB)"
        run systemctl restart systemd-journald
    fi
    for u in rsyslog.service syslog.socket; do
        # (enabled or running; not is-enabled --quiet, which is true for a "static" unit such as syslog.socket too: that
        # one can't be disabled, so every run reported it as a change)
        st=$(systemctl is-enabled "$u" 2>/dev/null || true)
        if [[ $st == enabled || $st == enabled-runtime ]] || systemctl is-active --quiet "$u" 2>/dev/null; then
            act "systemctl disable --now $u (it copied the journal to /var/log on the $FLASH)"
            run systemctl disable --now "$u"
        fi
    done
    [[ -d /var/log/journal ]] && info "the old persistent journal is still in /var/log/journal (journalctl --vacuum-size=1 or rm -r to free it)"
fi
for f in /tmp/kwb.log /tmp/kweb.log /tmp/kbridge.epochs /tmp/kbridge.bit /tmp/kbridge.spimode /tmp/kbridge.lock; do
    if [[ -e $f ]]; then act "rm $f (kiwi-offload's runtime files are in /run/kiwi-offload now)"; run rm -f "$f"; fi
done

# ==== 6c. the local network: advertised by DNS-SD (avahi), so host programs find the box without its address
say "local network (DNS-SD)"
if pkg_installed avahi-daemon; then
    # (kweb's port as configured: [kweb] port, else its default)
    KWEB_PORT=$(awk -F'[=;]' '/^\[/{s=$0} s=="[kweb]" && $1~/^[[:space:]]*port[[:space:]]*$/ {gsub(/[[:space:]]/,"",$2); print $2; exit}' \
        "$KO_DIR/kiwi-offload.conf" 2>/dev/null || true)
    [[ $KWEB_PORT =~ ^[0-9]+$ ]] || KWEB_PORT=8073
    sed -e "s|@KWEB_PORT@|$KWEB_PORT|g" -e "s|@VERSION@|$VERSION|g" "$SRC/config/avahi-kiwi-offload.service" > "$TMP/avahi-kiwi-offload.service"
    # (avahi-daemon reads /etc/avahi/services as it changes: nothing to restart, and kiwi-offload keeps running)
    put "$TMP/avahi-kiwi-offload.service" /etc/avahi/services/kiwi-offload.service 0644 root:root keep-running
    ((PUT_CHANGED)) || info "advertised as _kiwi-offload._tcp (kbridge 9073, kweb $KWEB_PORT)"
else
    info "no avahi-daemon: not advertised on the network (host programs need its address; apt-get install avahi-daemon to advertise it)"
fi

# ==== 6d. the login message: where everything is
if [[ -d /etc/update-motd.d ]]; then
    say "login message"
    sed -e "s|@DIR@|$KO_DIR|g" -e "s|@BOARD@|${BOARD_NAME%% (*}|g" "$SRC/config/motd-kiwi-offload" > "$TMP/motd-kiwi-offload"
    put "$TMP/motd-kiwi-offload" /etc/update-motd.d/50-kiwi-offload 0755 root:root keep-running
    ((PUT_CHANGED)) || info "/etc/update-motd.d/50-kiwi-offload is current"
fi

# ==== 7. systemd: kiwi-offload.target (kbridge + kweb services), at boot and now; the hardware watchdog
say "systemd units"
# (an earlier install had one kiwi-offload.service running both: replaced by the target and two services)
if [[ -e /etc/systemd/system/kiwi-offload.service ]]; then
    ensure_stopped
    act "remove the old kiwi-offload.service (now kiwi-offload.target + two services)"
    run systemctl disable kiwi-offload.service 2>/dev/null || true
    run rm -f /etc/systemd/system/kiwi-offload.service
fi
UNITS_CHANGED=0
# (a FlyDog has no kodma: its kbridge unit is the same without the ExecStartPre that loads it)
UNIT_SED=(); [[ $BOARD == rpi ]] && UNIT_SED=(-e '/^ExecStartPre=\/sbin\/modprobe kodma$/d')
[[ $BOARD == web888 ]] && UNIT_SED=(-e 's/^\(ExecStartPre=\/sbin\/modprobe\) kodma$/\1 w8ring/')
for u in "${UNITS[@]}"; do
    sed -e "s|@KO_DIR@|$KO_DIR|g" -e "s|@KO_USER@|$KO_USER|g" ${UNIT_SED[@]+"${UNIT_SED[@]}"} "$SRC/config/$u" > "$TMP/$u"
    put "$TMP/$u" "/etc/systemd/system/$u" 0644 root:root
    ((PUT_CHANGED)) && UNITS_CHANGED=1
done
if ((UNITS_CHANGED)) || [[ ${CHANGES[*]:-} == *"old kiwi-offload.service"* ]]; then
    act "systemctl daemon-reload"
    run systemctl daemon-reload
fi
for u in "${UNITS[@]}"; do
    if ! systemctl is-enabled --quiet "$u" 2>/dev/null; then
        act "systemctl enable $u"
        run systemctl enable "$u"
    fi
done
put "$SRC/$WATCHDOG_CONF" /etc/systemd/system.conf.d/kiwi-offload-watchdog.conf 0644 root:root keep-running
if ((PUT_CHANGED)); then
    act "systemctl daemon-reexec (the watchdog setting)"
    run systemctl daemon-reexec
fi
# the GPS 1 PPS input (stream gateware v22 drives P9_26; the FlyDog image EWP = the Pi's GPIO 23): /dev/pps0 before
# chrony starts, and chrony's PPS refclock (in its own file, written only when /dev/pps0 exists: chronyd exits on a
# missing PPS device)
# (a Web-888 needs none: its pulse goes to the FPGA, and kbridge's time is as good)
if [[ -n $PPS_UNIT ]]; then
    sed -e "s|@KO_DIR@|$KO_DIR|g" "$SRC/$PPS_UNIT" > "$TMP/kiwi-offload-pps.service"
    put "$TMP/kiwi-offload-pps.service" /etc/systemd/system/kiwi-offload-pps.service 0644 root:root
    if ((PUT_CHANGED)); then act "systemctl daemon-reload"; run systemctl daemon-reload; fi
    if ! systemctl is-enabled --quiet kiwi-offload-pps.service 2>/dev/null; then
        act "systemctl enable kiwi-offload-pps.service"; run systemctl enable kiwi-offload-pps.service
    fi
    if ! systemctl is-active --quiet kiwi-offload-pps.service 2>/dev/null; then
        act "systemctl start kiwi-offload-pps.service, then restart chrony (its PPS refclock)"
        run systemctl start kiwi-offload-pps.service || warn "kiwi-offload-pps.service failed: chrony uses GPS alone"
        run systemctl restart chrony 2>/dev/null || true
    fi
fi
# the HPSDR bridge, on a FlyDog only (its Pi has the CPU for it; a Beagle has not): the binary for this OS, its unit
# and its options file (written once, never replaced). Installed, NOT enabled or started; once the owner has enabled
# it, a new binary or unit restarts it if it runs.
HPSDR_UNIT=kiwi-offload-hpsdr.service
HPSDR_STATE=
if [[ $BOARD == rpi ]]; then
    say "HPSDR bridge (FlyDog only; installed, not enabled)"
    put "$SRC/$BIN_HPSDR" /usr/local/bin/kiwi-hpsdr-bridge 0755 root:root keep-running
    HPSDR_CHANGED=$PUT_CHANGED
    put "$SRC/config/$HPSDR_UNIT" "/etc/systemd/system/$HPSDR_UNIT" 0644 root:root keep-running
    if ((PUT_CHANGED)); then HPSDR_CHANGED=1; act "systemctl daemon-reload"; run systemctl daemon-reload; fi
    if [[ ! -e /etc/default/kiwi-offload-hpsdr ]]; then
        put "$SRC/config/kiwi-offload-hpsdr.default" /etc/default/kiwi-offload-hpsdr 0644 root:root keep-running
    fi
    if systemctl is-active --quiet "$HPSDR_UNIT" 2>/dev/null; then
        if ((HPSDR_CHANGED)); then
            act "systemctl restart $HPSDR_UNIT (a new bridge or unit)"
            run systemctl restart "$HPSDR_UNIT" || warn "$HPSDR_UNIT did not restart: journalctl -u $HPSDR_UNIT"
        fi
        HPSDR_STATE="running ($(systemctl is-enabled "$HPSDR_UNIT" 2>/dev/null || echo ?))"
    elif systemctl is-enabled --quiet "$HPSDR_UNIT" 2>/dev/null; then
        HPSDR_STATE="enabled, not running (systemctl start $HPSDR_UNIT; journalctl -u $HPSDR_UNIT)"
    else
        HPSDR_STATE="installed, off: sudo systemctl enable --now $HPSDR_UNIT (options: /etc/default/kiwi-offload-hpsdr)"
    fi
    info "$HPSDR_UNIT: $HPSDR_STATE"
fi
# the configuration names the FPGA image and eCPU code: they must be in the install directory
if [[ -r $CONF ]]; then
    for k in bitstream aout; do
        v=$(sed -n '/^\[kbridge\]/,/^\[/{s/^[[:space:]]*'"$k"'[[:space:]]*=[[:space:]]*\([^;#[:space:]]*\).*/\1/p}' "$CONF" | head -1)
        [[ -z $v || -f $KO_DIR/$v || -f $v ]] || warn "$CONF: $k = $v, but there is no $KO_DIR/$v"
    done
fi
START_RESULT="not started (--no-start)"
if ((START)); then
    if systemctl is-active --quiet "$UNIT" 2>/dev/null && ! ((STOPPED)); then
        START_RESULT="running (nothing it uses changed: not restarted)"
        if ((ADMIN_PW_NEW)); then              # (only kweb reads admin_password, and only when it starts)
            act "systemctl restart kiwi-offload-kweb.service (the new admin_password)"
            if run systemctl restart kiwi-offload-kweb.service; then
                START_RESULT="running (kweb $( ((DRY)) && echo 'would be ' || true )restarted for the new admin_password; nothing else changed)"
            else
                warn "kiwi-offload-kweb.service did not restart: journalctl -u kiwi-offload-kweb, tail /run/kiwi-offload/kweb.log"
            fi
        fi
        info "$START_RESULT"
    else
        ensure_stopped       # kbridge/kweb started by hand would hold the hardware lock
        # (a service that failed repeatedly is held by systemd's start limit until its state is reset)
        run systemctl reset-failed "${UNITS[@]}" 2>/dev/null || true
        act "systemctl start $UNIT"
        if ((DRY)); then
            START_RESULT="would be started"
        elif systemctl start "$UNIT"; then
            START_RESULT="started"
            "$KO_DIR/kiwi-offload.sh" status "$CONF" | sed 's/^/   /' || true
        else
            START_RESULT="FAILED to start (journalctl -u kiwi-offload-kbridge -u kiwi-offload-kweb; /run/kiwi-offload/kwb.log, /run/kiwi-offload/kweb.log)"
            warn "$UNIT did not start: journalctl -u kiwi-offload-kbridge -u kiwi-offload-kweb, tail /run/kiwi-offload/kwb.log /run/kiwi-offload/kweb.log"
            tail -n 5 /run/kiwi-offload/kwb.log /run/kiwi-offload/kweb.log 2>/dev/null | sed 's/^/   /' || true
        fi
    fi
elif ((STOPPED)); then
    START_RESULT="stopped for the update and NOT started again (--no-start): systemctl start $UNIT"
fi

# ==== summary
say "summary$( ((DRY)) && echo ' (dry run: nothing was changed)' )"
info "version $VERSION in $KO_DIR (kbridge as root, kweb as $KO_USER), kernel $KVER"
if ((${#CHANGES[@]})); then
    info "$( ((DRY)) && echo 'would change' || echo 'changed' ):"
    for c in "${CHANGES[@]}"; do info "  - $c"; done
else
    info "nothing to change: already installed"
fi
info "$UNIT: $START_RESULT"
[[ -n $HPSDR_STATE ]] && info "$HPSDR_UNIT (the HPSDR bridge): $HPSDR_STATE"
port=$(sed -n '/^\[kweb\]/,/^\[/{s/^[[:space:]]*port[[:space:]]*=[[:space:]]*\([0-9]*\).*/\1/p}' "$CONF" 2>/dev/null | head -1 || true)
ip=$(hostname -I 2>/dev/null | tr ' ' '\n' | awk '/^169\.254\./ { l = l ? l : $0; next } NF && !a { a = $0 } END { print a ? a : l }' || true)
for n in "${NOTES[@]}"; do info "NOTE: $n"; done
for w in "${WARNINGS[@]}"; do info "WARNING: $w"; done
if ((${#REBOOT[@]})); then             # (a FlyDog's boot settings: never rebooted from here)
    info "REBOOT NEEDED$( ((DRY)) && echo ' (once installed)' ): boot settings that take effect at the next boot:"
    for r in "${REBOOT[@]}"; do info "  - $r"; done
    if ((${SPI_OFF:-0})); then
        info "  Until then there is no SPI: kbridge can't reach the FPGA. Reboot: sudo reboot"
    else
        info "  Until then kbridge reads the stream in 4 KB SPI transfers (less throughput). Reboot when convenient: sudo reboot"
    fi
fi
info "web: http://${ip:-$HOSTNAME_HINT}:${port:-8073}/   health and status: kiwi-offload"
info "logs: /run/kiwi-offload/kwb.log (kbridge), /run/kiwi-offload/kweb.log (kweb)   time: chronyc sources"
# the admin page and its password, last on every run (new or kept): re-running the installer is the way to find it
# again. A dry run's new password is not written, so it is not shown.
if [[ -n $ADMIN_PW ]] && ! ((ADMIN_PW_NEW && DRY)); then
    if ((ADMIN_PW_NEW)); then
        case $START_RESULT in
            started|*"kweb restarted"*) how="new, random; kweb runs with it now" ;;
            *) how="new, random; kweb uses it from its next start: systemctl restart kiwi-offload-kweb" ;;
        esac
    else
        how="kept"
    fi
    info "------------------------------------------------------------------------"
    info "admin page: http://${ip:-$HOSTNAME_HINT}:${port:-8073}/admin.html"
    info "password:   $ADMIN_PW   ($how)"
    info "            [kweb] admin_password in $CONF: change it there (then"
    info "            systemctl restart kiwi-offload-kweb) or on the admin page"
    info "------------------------------------------------------------------------"
elif ((ADMIN_PW_NEW && DRY)); then
    info "admin page: http://${ip:-$HOSTNAME_HINT}:${port:-8073}/admin.html (a random password would be set and shown here)"
fi
