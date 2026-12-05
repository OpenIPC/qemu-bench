#!/bin/bash
# Novatek NT98332 (NA51103) in AArch64, as the Xiongmai NBD80N36RA-KL-V3
# runs it: boot its whole 16 MiB SPI NOR image through the board's own
# loader and U-Boot, which load the arm64 kernel from the romfs (the stock
# 4.19.148, or OpenIPC's 5.10 put there in its place), with the GUI on the
# QEMU display, a USB mouse and a SATA disk.
#
#   FLASH=nor.bin [DISK=disk.img] [LAN=fake|none] bash qemu-boot/run-nt98332-a64.sh
#
# The stock application calls Xiongmai's cloud with the board's serial, so
# the network gives it no way out (restrict=on, as run-nt98332.sh; OPEN_NET=1
# lets the guest out on purpose): the board's static 192.168.1.10 on
# 192.168.1.0/24, its web UI at http://127.0.0.1:8080/ and NetIP (34567) at
# 127.0.0.1:34567.  LAN=fake also relays the IP camera's
# address (192.168.1.20:554) to a qemu-boot/fake-ipcam.py on the host's
# port FAKE_RTSP (18554); LAN=none gives the board no NIC at all.
#
# The image is written to (env, logs, settings): keep a copy of the dump.
# The dump's environment (flash 0x50000) is valid, from a board that has
# booted once; its console is off unless the environment has xmuart=0
# (docs/novatek.md, "NT98332 in AArch64").
set -e
cd "$(dirname "$0")/.."

QEMU=${QEMU:-./qemu-src/build/qemu-system-aarch64}
: "${FLASH:?set FLASH to a NBD80N36RA-KL-V3 NOR image}"
DISK=${DISK:-qemu-boot/sata-nt98332.img}

[ -f "$DISK" ] || truncate -s 2G "$DISK"

if [ "${LAN:-}" = none ]; then
    NET=(-nic none)
else
    USER=user,net=192.168.1.0/24,host=192.168.1.1,dhcpstart=192.168.1.10
    [ "${OPEN_NET:-}" = 1 ] || USER+=",restrict=on"
    USER+=",hostfwd=tcp:127.0.0.1:8080-192.168.1.10:80"
    USER+=",hostfwd=tcp:127.0.0.1:34567-192.168.1.10:34567"
    if [ "${LAN:-}" = fake ]; then
        USER+=",guestfwd=tcp:192.168.1.20:554-cmd:python3 qemu-boot/fake-ipcam.py --relay ${FAKE_RTSP:-18554}"
    fi
    NET=(-nic "$USER")
fi

exec "$QEMU" -M nt98332,flash-file="$FLASH" -m 1G \
    -serial mon:stdio \
    -device usb-mouse,bus=usb-bus.1 -device usb-kbd,bus=usb-bus.0 \
    -drive if=ide,index=0,format=raw,file="$DISK" \
    "${NET[@]}" "$@"
