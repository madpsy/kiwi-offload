#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-or-later
# build.sh <work folder> <uboot|kernel|rootfs|image|pack> ...: the Web-888's SD card. In Debian 12 with its packages build-essential
# crossbuild-essential-armhf bison flex swig libssl-dev libgnutls28-dev python3-dev python3-setuptools bc cpio rsync kmod
# device-tree-compiler mmdebstrap dosfstools mtools e2fsprogs fdisk (rootfs, image: as root, e.g. in a container, on a
# machine that runs armhf programs through qemu-user). The work folder holds src/uboot (Debian's u-boot 2023.01, unpacked),
# src/linux-6.6.* (kernel.org, unpacked) and kiwi-offload.tar.gz (a release: ./build.sh beagle); results go to its out/.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd); repo=$(cd "$here/../.." && pwd)
work=$(cd "$1" && pwd); shift; out=$work/out; mkdir -p "$out"
export CROSS_COMPILE=arm-linux-gnueabihf- KBUILD_BUILD_USER=kiwi-offload KBUILD_BUILD_HOST=build
J=${JOBS:-8}

uboot() {
    local s=$work/src/uboot; cd "$s"
    cp "$here/zynq-web888.dts" "$here/zynq-web888-u-boot.dtsi" arch/arm/dts/
    grep -q zynq-web888 arch/arm/dts/Makefile || sed -i 's/^dtb-$(CONFIG_ARCH_ZYNQ) += \\/&\n\tzynq-web888.dtb \\/' arch/arm/dts/Makefile
    mkdir -p board/xilinx/zynq/zynq-web888; cp "$here/ps7_init_gpl.c" board/xilinx/zynq/zynq-web888/
    export ARCH=arm; make -s mrproper; make -s xilinx_zynq_virt_defconfig
    scripts/kconfig/merge_config.sh -m .config "$here/uboot.config" > /dev/null; make -s olddefconfig; missing "$here/uboot.config"
    make -s -j"$J"
    cp spl/boot.bin u-boot.img "$out/"
}
# the settings that didn't take (a dependency is missing)
missing() {
    local l
    while read -r l; do
        case $l in CONFIG_*) grep -qxF -- "$l" .config || echo "not set as asked: $l";;
                   "# CONFIG_"*" is not set") l=${l#\# }; grep -q "^${l%% *}=" .config && echo "still on: ${l%% *}" || true;; esac
    done < "$1"
}
kernel() {
    cd "$work"/src/linux-6.6.*/; export ARCH=arm
    cp "$here/zynq-web888.dts" arch/arm/boot/dts/xilinx/
    grep -q zynq-web888 arch/arm/boot/dts/xilinx/Makefile || sed -i 's/^dtb-$(CONFIG_ARCH_ZYNQ) += \\/&\n\tzynq-web888.dtb \\/' arch/arm/boot/dts/xilinx/Makefile
    make -s multi_v7_defconfig
    # every other platform off: their drivers go with them
    grep -oE '^CONFIG_ARCH_[A-Z0-9_]+=y' arch/arm/configs/multi_v7_defconfig | grep -vE 'ARCH_(ZYNQ|MULTI_V7)=' | sed -E 's/^(.*)=y$/# \1 is not set/' > "$work/noarch.config"
    scripts/kconfig/merge_config.sh -m .config "$work/noarch.config" "$here/kernel.config" > /dev/null; make -s olddefconfig; missing "$here/kernel.config"
    make -s -j"$J" zImage modules xilinx/zynq-web888.dtb
    local v; v=$(make -s kernelrelease)
    make -s -C "$PWD" M="$repo/bridge/w8ring" modules
    rm -rf "$out/kernel"; mkdir -p "$out/kernel/boot"
    make -s INSTALL_MOD_PATH="$out/kernel" INSTALL_MOD_STRIP=1 modules_install
    install -D -m 644 "$repo/bridge/w8ring/w8ring.ko" "$out/kernel/lib/modules/$v/extra/w8ring.ko"
    rm -f "$out/kernel/lib/modules/$v/"{build,source}; depmod -b "$out/kernel" "$v"
    cp arch/arm/boot/zImage "$out/kernel/boot/vmlinuz-$v"; cp arch/arm/boot/dts/xilinx/zynq-web888.dtb "$out/kernel/boot/"
    cp .config "$out/kernel/boot/config-$v"; echo "$v" > "$out/kernel/version"
}

# Debian 12 (armhf). Login: debian / web888, by SSH too, or an SSH key from the card's boot partition (files/firstboot.sh).
# The packages are kept in base.tar: delete it for newer ones
rootfs() {
    local v; v=$(cat "$out/kernel/version"); rm -rf "$out/root"
    [ -f "$out/base.tar" ] || mmdebstrap --architectures=armhf --variant=minbase --mode=root --skip=check/qemu --aptopt='Acquire::Languages "none"' \
        --include=systemd,systemd-sysv,systemd-resolved,udev,dbus,kmod,openssh-server,sudo,chrony,avahi-daemon,libnss-mdns,ca-certificates,curl,nano,less,procps,psmisc,iproute2,iputils-ping,ethtool,i2c-tools,usbutils,fdisk,e2fsprogs,dosfstools,xz-utils \
        bookworm "$out/base.tar" http://deb.debian.org/debian
    mkdir "$out/root"; tar -C "$out/root" -xf "$out/base.tar"
    local r=$out/root
    cp -a "$out/kernel/lib/modules" "$r/usr/lib/"; chown -R 0:0 "$r/usr/lib/modules"
    echo web-888 > "$r/etc/hostname"; printf '127.0.0.1 localhost\n127.0.1.1 web-888\n::1 localhost ip6-localhost\n' > "$r/etc/hosts"
    printf '/dev/mmcblk0p2 / ext4 noatime,commit=60,errors=remount-ro 0 1\n/dev/mmcblk0p1 /boot/firmware vfat defaults,umask=077 0 2\n' > "$r/etc/fstab"
    # (no DHCP server, such as a cable straight to a PC: 169.254.88.88, or another 169.254 address if that one is taken, until
    # a lease comes)
    printf '[Match]\nName=eth0\n[Network]\nDHCP=yes\nLinkLocalAddressing=yes\nIPv4LLStartAddress=169.254.88.88\nMulticastDNS=no\nLLMNR=no\n' > "$r/etc/systemd/network/eth0.network"
    # (without a cable: on after 20 s, not 2 min)
    mkdir -p "$r/etc/systemd/system/systemd-networkd-wait-online.service.d"
    printf '[Service]\nExecStart=\nExecStart=/lib/systemd/systemd-networkd-wait-online --any --timeout=20\n' > "$r/etc/systemd/system/systemd-networkd-wait-online.service.d/web888.conf"
    mkdir -p "$r/boot/firmware" "$r/opt/kiwi-offload" "$r/etc/ssh/sshd_config.d"
    printf 'PasswordAuthentication yes\nPermitRootLogin prohibit-password\n' > "$r/etc/ssh/sshd_config.d/kiwi-offload.conf"
    tar -C "$r/opt/kiwi-offload" --strip-components=1 --no-same-owner -xzf "$work/kiwi-offload.tar.gz"
    install -m 755 "$here/files/firstboot.sh" "$r/usr/local/sbin/web888-firstboot"
    install -D -m 755 "$here/files/motd" "$r/etc/update-motd.d/60-web888"; : > "$r/etc/motd"
    install -m 644 "$here/files/web888-key.service" "$here/files/web888-firstboot.service" "$r/etc/systemd/system/"
    chroot "$r" /bin/sh -e <<'X'
useradd -m -s /bin/bash -G sudo,adm,dialout,i2c debian 2>/dev/null || useradd -m -s /bin/bash -G sudo,adm,dialout debian
echo debian:web888 | chpasswd; grep ^debian: /etc/shadow | cut -d: -f2 > /etc/web888-default; chmod 600 /etc/web888-default
echo 'debian ALL=(ALL:ALL) NOPASSWD: ALL' > /etc/sudoers.d/debian; chmod 440 /etc/sudoers.d/debian
systemctl enable systemd-networkd systemd-resolved ssh chrony avahi-daemon web888-key web888-firstboot serial-getty@ttyPS0 >/dev/null 2>&1
rm -f /etc/ssh/ssh_host_* /var/lib/dbus/machine-id; : > /etc/machine-id
rm -rf /var/cache/apt/archives/*.deb /var/lib/apt/lists/*
X
    ln -sf ../run/systemd/resolve/stub-resolv.conf "$r/etc/resolv.conf"; echo "$v" > "$out/root.version"
    rm -f "$r"/etc/.resolv.conf*        # (the build machine's name server)
}
# the image: a FAT partition the processor starts from, and Debian's
image() {
    local v img=$out/web888.img fat=$out/fat.img ext=$out/ext.img; v=$(cat "$out/kernel/version"); rm -f "$img" "$fat" "$ext"
    truncate -s 128M "$fat"; mkfs.vfat -F 32 -n WEB888 "$fat" > /dev/null
    printf 'default kiwi\ntimeout 0\nlabel kiwi\n  kernel /vmlinuz\n  fdt /zynq-web888.dtb\n  append root=/dev/mmcblk0p2 rootwait rw console=ttyPS0,115200 net.ifnames=0 panic=10\n' > "$out/extlinux.conf"
    mmd -i "$fat" ::/extlinux; mcopy -i "$fat" "$out/extlinux.conf" ::/extlinux/
    mcopy -i "$fat" "$out/boot.bin" "$out/u-boot.img" "$out/kernel/boot/zynq-web888.dtb" ::/
    mcopy -i "$fat" "$out/kernel/boot/vmlinuz-$v" ::/vmlinuz; mcopy -i "$fat" "$here/files/README.txt" ::/
    truncate -s "$(( $(du -sm "$out/root" | cut -f1) * 5 / 4 + 300 ))M" "$ext"
    mke2fs -q -t ext4 -L web888 -d "$out/root" "$ext"
    truncate -s "$(( 129 * 1048576 + $(stat -c %s "$ext") + 1048576 ))" "$img"
    printf 'label: dos\n2048,262144,c,*\n264192,%s,83\n' $(( $(stat -c %s "$ext") / 512 )) | sfdisk -q "$img"
    dd if="$fat" of="$img" bs=1M seek=1 conv=notrunc status=none; dd if="$ext" of="$img" bs=1M seek=129 conv=notrunc,sparse status=none
    rm "$fat" "$ext"; ls -la "$img"
}
# what people download: for Raspberry Pi Imager, balenaEtcher or xz -dc | dd. Refuses an image with anybody's keys in it
pack() {
    local n=kiwi-offload-web888.img
    ! mdir -b -i "$out/web888.img@@1M" ::/ | grep -i authorized_keys || { echo "an SSH key is on the image" >&2; exit 1; }
    ! find "$out/root/home" "$out/root/root" "$out/root/etc/ssh" -name authorized_keys -o -name 'ssh_host_*' | grep . || { echo "keys in the system" >&2; exit 1; }
    ! ls "$out"/root/etc/.resolv.conf* 2>/dev/null || { echo "the build machine's network settings are on the image" >&2; exit 1; }
    [ ! -s "$out/root/etc/machine-id" ] || { echo "a machine ID is on the image" >&2; exit 1; }
    xz -T"$J" -6 -c "$out/web888.img" > "$out/$n.xz"; ( cd "$out"; sha256sum "$n.xz" > "$n.xz.sha256"; ls -la "$n.xz" )
}
for t in "$@"; do ( "$t" ); done
