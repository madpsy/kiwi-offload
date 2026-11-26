#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# web888-firstboot key: at every start, the SSH keys in the boot partition's authorized_keys become the user debian's, and
# missing host keys are made. web888-firstboot install: once, the root partition grows to the card's size and kiwi-offload
# is installed. (The login message: files/motd.)
case $1 in
key)
    [ -e /etc/ssh/ssh_host_ed25519_key ] || ssh-keygen -A
    k=/boot/firmware/authorized_keys; h=/home/debian/.ssh
    if [ -s $k ] && ! cmp -s $k $h/authorized_keys.card; then
        install -d -o debian -g debian -m 700 $h
        { cat $h/authorized_keys 2>/dev/null; tr -d '\r' < $k; echo; } | awk 'NF && !s[$0]++' > $h/new
        chown debian:debian $h/new; chmod 600 $h/new; mv $h/new $h/authorized_keys; cp $k $h/authorized_keys.card
    fi ;;
install)
    c=/boot/firmware/first-start.txt; { echo "Linux started"; ip -br a; dmesg; } > $c 2>&1; sync     # (readable on any PC)
    echo ', +' | sfdisk -q --no-reread --force -N 2 /dev/mmcblk0 && { partx -u /dev/mmcblk0; resize2fs /dev/mmcblk0p2; }
    /opt/kiwi-offload/tools/install.sh --user debian && systemctl disable web888-firstboot.service
    grep -v 'password:' /var/log/web888-firstboot.log >> $c; journalctl -b -o cat -u kiwi-offload-kbridge >> $c; sync ;;
esac
