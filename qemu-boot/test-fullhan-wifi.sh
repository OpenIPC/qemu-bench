#!/bin/bash
# An OpenIPC FH8856V100 release with the MediaTek MT7601U USB adapter
# (mt7601u-wifi, 148f:7601) on the DWC2 host, brought up the way a camera
# does it: the U-Boot environment names the Wi-Fi profile (wlandev) and the
# network (wlanssid / wlanpass), and S40network does the rest.  Ethernet is
# unplugged, so a lease can only come over Wi-Fi.
#
# The checks are what OpenIPC/firmware#3270 reported broken:
#   - wlan0 joins the WPA2-PSK access point, takes a lease and pings the host;
#   - iwgetid reads the SSID back (the driver answered SIOCGIWESSID with
#     -EFAULT, which failed wpa_supplicant's 4-way handshake on -D wext);
#   - rmmod, twice, with a reload and a new lease between (the driver crashed
#     the kernel: this kernel's fh_otg leaves urb->unlinked at 0 on a killed
#     URB).
#
# The release has to carry mt7601sta.ko: OpenIPC/firmware#3341 put it in
# fh8856v100_lite on 2026-12-24.  --driver replaces it with another build, to
# compare two.  --wlandev names another profile, for a camera's own image.
#
#   bash qemu-boot/test-fullhan-wifi.sh [--kernel uImage]
#       [--rootfs rootfs.squashfs] [--driver mt7601sta.ko] [--wlandev NAME]
#       [--qemu PATH] [--dir qemu-boot] [--timeout 120] [--keep DIR]
set -euo pipefail

SOC=fh8856v100
QEMU=./qemu-src/build/qemu-system-arm
DIR=qemu-boot
KERNEL=
ROOTFS=
DRIVER=
WLANDEV=mt7601sta-generic
TIMEOUT=120
KEEP=
PSK=openipc-twin
while [ $# -gt 0 ]; do
    case "$1" in
        --kernel) KERNEL=$2; shift 2 ;;
        --rootfs) ROOTFS=$2; shift 2 ;;
        --driver) DRIVER=$2; shift 2 ;;
        --wlandev) WLANDEV=$2; shift 2 ;;
        --qemu) QEMU=$2; shift 2 ;;
        --dir) DIR=$2; shift 2 ;;
        --timeout) TIMEOUT=$2; shift 2 ;;
        --keep) KEEP=$2; shift 2 ;;
        *) echo "unknown option $1" >&2; exit 2 ;;
    esac
done
KERNEL=${KERNEL:-$DIR/uImage.$SOC}
ROOTFS=${ROOTFS:-$DIR/rootfs.squashfs.$SOC}
for f in "$KERNEL" "$ROOTFS"; do
    [ -f "$f" ] || { echo "$f missing (qemu-boot/fetch-openipc-lite.sh" \
                     "$SOC $DIR)" >&2; exit 2; }
done

WORK=$(mktemp -d)
QPID=
cleanup() {
    [ -n "$QPID" ] && kill "$QPID" 2>/dev/null || true
    if [ -n "$KEEP" ]; then
        mkdir -p "$KEEP" && cp "$WORK"/*.log "$KEEP"/ 2>/dev/null || true
    fi
    rm -rf "$WORK"
}
trap cleanup EXIT

unsquashfs -q -n -d "$WORK/root" "$ROOTFS" > /dev/null
KO=$(find "$WORK/root/lib/modules" -name mt7601sta.ko | head -1)
[ -n "$KO" ] || { echo "$ROOTFS has no mt7601sta.ko" >&2; exit 2; }
[ -z "$DRIVER" ] || cp "$DRIVER" "$KO"
cat > "$WORK/root/etc/init.d/S99zqemuwifi" <<'EOF'
#!/bin/sh
# qemu-boot/test-fullhan-wifi.sh: report what S40network made of the adapter.
[ "$1" = start ] || exit 0
(
    exec > /dev/console 2>&1
    say() { echo "QEMU-WIFI: $*"; }
    report() {
        i=0
        while [ $i -lt 20 ] && ! ip -4 addr show wlan0 2>/dev/null | grep -q inet; do
            sleep 1; i=$((i + 1))
        done
        say "$1 addr $(ip -4 addr show wlan0 2>/dev/null | grep inet)"
        say "$1 ssid [$(iwgetid wlan0 -r)]"
        say "$1 ping $(ping -c 3 -W 3 10.0.2.2 2>&1 | grep transmitted)"
    }
    unload() {
        ifdown -f wlan0
        ifconfig wlan0 down
        rmmod mt7601sta; r=$?
        # the crash came from a tasklet, after rmmod had returned
        sleep 2
        say "$1 rmmod $r"
    }
    for d in /sys/bus/usb/devices/*; do
        [ -f "$d/idVendor" ] &&
            say "usb $(cat "$d/idVendor"):$(cat "$d/idProduct")"
    done
    report boot
    unload first
    modprobe mt7601sta
    sleep 1
    ifup -f wlan0
    report reload
    unload second
    say done
) &
EOF
chmod 755 "$WORK/root/etc/init.d/S99zqemuwifi"
mksquashfs "$WORK/root" "$WORK/rootfs.sqfs" -comp xz -all-root -noappend \
    -quiet -no-progress > /dev/null

# 16 MiB, for the report script may not fit the 5120 KiB slot of the release
KB=$(( ( $(stat -c %s "$WORK/rootfs.sqfs") + 65535 ) / 65536 * 64 ))
python3 - "$WORK/flash.bin" "$KERNEL" "$WORK/rootfs.sqfs" "wlandev=$WLANDEV" \
    wlanssid=OpenIPC "wlanpass=$PSK" netmode=wifi <<'PY'
import struct, sys, zlib
out, kernel, root = sys.argv[1:4]
env = b''.join(v.encode() + b'\0' for v in sys.argv[4:]) + b'\0'
env = env.ljust(0x10000 - 4, b'\0')
img = bytearray(b'\xff' * (16 << 20))
for at, d in ((0x40000, struct.pack('<I', zlib.crc32(env)) + env),
              (0x50000, open(kernel, 'rb').read()),
              (0x250000, open(root, 'rb').read())):
    img[at:at + len(d)] = d
assert len(img) == 16 << 20
open(out, 'wb').write(img)
PY
MTD="spi_flash:256k(boot),64k(env),2048k(kernel),${KB}k(rootfs),-(rootfs_data)"

timeout "$TIMEOUT" "$QEMU" -M "$SOC,flash-file=$WORK/flash.bin" \
    -kernel "$KERNEL" -nic none -netdev user,id=w \
    -device "mt7601u-wifi,netdev=w,ssid=OpenIPC,psk=$PSK,trace=on" \
    -append "mem=40M console=ttyS0,115200 panic=20 root=/dev/mtdblock3 rootfstype=squashfs init=/init mtdparts=$MTD" \
    -display none -monitor none -serial "file:$WORK/console.log" -no-reboot \
    -d guest_errors -D "$WORK/qemu.log" < /dev/null &
QPID=$!
for _ in $(seq "$TIMEOUT"); do
    grep -aq 'QEMU-WIFI: done' "$WORK/console.log" 2>/dev/null && break
    kill -0 "$QPID" 2>/dev/null || break
    sleep 1
done
kill "$QPID" 2>/dev/null || true
wait "$QPID" 2>/dev/null || true
QPID=

fail=0
check() {
    if grep -aqE "$2" "${3:-$WORK/console.log}"; then
        echo "  PASS: $1"
    else
        echo "  FAIL: $1"
        fail=1
    fi
}
echo "$SOC, mt7601u-wifi, wlandev=$WLANDEV:"
check "the adapter enumerated" 'QEMU-WIFI: usb 148f:7601'
check "access point: WPA2 handshake completed" 'EAPOL message 4 ok' "$WORK/qemu.log"
for n in boot reload; do
    check "$n: a lease on wlan0" "QEMU-WIFI: $n addr .*inet 10\.0\.2\."
    check "$n: iwgetid names the network" "QEMU-WIFI: $n ssid \[OpenIPC\]"
    check "$n: the host answers over Wi-Fi" \
        "QEMU-WIFI: $n ping 3 packets transmitted, [1-3] (packets )?received"
done
check "first unload" 'QEMU-WIFI: first rmmod 0'
check "second unload" 'QEMU-WIFI: second rmmod 0'
if grep -aqE 'Oops|Unable to handle|BUG:|Kernel panic' "$WORK/console.log"; then
    echo "  FAIL: a kernel oops"
    fail=1
fi
if [ $fail -ne 0 ]; then
    echo "--- console (tail) ---"
    tail -40 "$WORK/console.log"
fi
exit $fail
