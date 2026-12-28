#!/bin/bash
# Boot an OpenIPC Fullhan release (uImage.<soc> + rootfs.squashfs.<soc>, as
# fetch-openipc-lite.sh leaves them) to its login prompt and check what it
# did on the way.
#
# OpenIPC publishes no Fullhan bootloader, and its kernels have no RAM disk
# driver, so the kernel is booted with -kernel and its root is the SquashFS
# on the SPI NOR: a synthetic 8 MiB image laid out the OpenIPC way,
#
#   256k(boot),64k(env),2048k(kernel),5120k(rootfs),-(rootfs_data)
#
# env holds a valid U-Boot environment, as on a camera. OpenIPC's
# fw_printenv finds it by CRC when there is no /etc/fw_env.config, and
# with none to find it CRCs 64-256 KiB at every 4 KiB of the whole flash:
# seconds per call, a dozen calls on the way to login.
#
# The checks:
#   - "Welcome to OpenIPC" and the login prompt: the kernel booted on the
#     timers, interrupt controller and UART, and read its root over SPI0
#     (the FH SPIC on V200, through the AXI DMAC) from the NOR;
#   - a DHCP lease from QEMU's user network: the GMAC, its PHY and the
#     interrupts that carry its frames;
#   - JFFS2 nodes in rootfs_data afterwards: the overlay was erased and
#     programmed through the SPI controller and written back to the image
#     (the 3.0.8 kernels' m25p80 also waits for WEL to clear after every
#     erase and program);
#
# On fh8626v100, whose release is Linux 7.3 with majestic on openfullhan's
# modules (OpenIPC/firmware#3404), also:
#   - load_fullhan finds the machine's default sensor, the GC2053, on I2C0;
#   - in a second boot with a script as PID 1: majestic starts its SDK on
#     fh_media (fh-csi, fh-isp, fh-pae, fh-jpeg), and /image.jpg and ten
#     seconds of /video.mp4, fetched inside the guest and brought out in
#     rootfs_data, decode here as 1920x1080. majestic needs video0.size
#     there: by default it asks this sensor for 2560x1440
#     (OpenIPC/majestic#518). Every picture's mean luma is within 4 of the
#     snapshot's. Without ffprobe on the host only their sizes
#     and markers are checked.
#
#   bash qemu-boot/test-fullhan-boot.sh --soc fh8852v200 \
#       [--machine fh8852v200] [--qemu ./qemu-src/build/qemu-system-arm] \
#       [--dir qemu-boot] [--timeout 120]
set -euo pipefail

SOC=fh8852v200
MACHINE=
QEMU=./qemu-src/build/qemu-system-arm
DIR=qemu-boot
TIMEOUT=120
while [ $# -gt 0 ]; do
    case "$1" in
        --soc) SOC=$2; shift 2 ;;
        --machine) MACHINE=$2; shift 2 ;;
        --qemu) QEMU=$2; shift 2 ;;
        --dir) DIR=$2; shift 2 ;;
        --timeout) TIMEOUT=$2; shift 2 ;;
        *) echo "unknown option $1" >&2; exit 2 ;;
    esac
done
MACHINE=${MACHINE:-$SOC}
KERNEL=$DIR/uImage.$SOC
ROOTFS=$DIR/rootfs.squashfs.$SOC
# The uImage header's name, "Linux-<version>", at 32.
KVER=$(dd if="$KERNEL" bs=1 skip=32 count=32 status=none | tr -d '\0')

MEM=40M
ENV=
MAJESTIC=0
case $SOC in
    fh8626v100)
        MTDID=spi0.0                   # 7.3, despite the suffix
        # The DT reserves media memory up to the top of 64 MB, and
        # load_fullhan writes osmem and reboots until it reads 64M.
        MEM=64M
        ENV=osmem=64M
        MAJESTIC=1
        ;;
    *v100) MTDID=spi_flash ;;          # the 3.0.8 m25p80 platform data's
    *)     MTDID=spi0.0 ;;
esac
# Where rootfs_data starts: 0x750000 by mtdparts=, but fh8626v100's 7.3
# ignores that, splits its "firmware" partition (from 0x50000) itself, and
# puts rootfs_data, mtd5, at the first erase block after the SquashFS.
DATA=$((0x750000))
[ $MAJESTIC -eq 1 ] &&
    DATA=$((0x250000 + (($(stat -c %s "$ROOTFS") + 0xffff) & ~0xffff)))
APPEND="mem=$MEM console=ttyS0,115200 panic=20 root=/dev/mtdblock3"
APPEND="$APPEND rootfstype=squashfs init=/init"
APPEND="$APPEND mtdparts=$MTDID:256k(boot),64k(env),2048k(kernel),5120k(rootfs),-(rootfs_data)"

WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT
IMG=$WORK/flash.bin
LOG=$WORK/serial.log

# $1: the image, laid out as above
make_image() {
    head -c $((8 << 20)) /dev/zero | tr '\0' '\377' > "$1"
    python3 - "$1" "$ENV" <<'EOF'
import struct, sys, zlib
data = b''.join(v.encode() + b'\0' for v in sys.argv[2].split()) + b'\0'
data = data.ljust(0x10000 - 4, b'\0')
with open(sys.argv[1], 'r+b') as f:
    f.seek(0x40000)
    f.write(struct.pack('<I', zlib.crc32(data)) + data)
EOF
    dd if="$KERNEL" of="$1" bs=64k seek=5 conv=notrunc status=none
    dd if="$ROOTFS" of="$1" bs=64k seek=37 conv=notrunc status=none
}
make_image "$IMG"

timeout "$TIMEOUT" "$QEMU" -M "$MACHINE,flash-file=$IMG" \
    -kernel "$KERNEL" -append "$APPEND" \
    -display none -monitor none -serial "file:$LOG" \
    -nic user,restrict=on &
QPID=$!

fail=0
# $1: what; $2: file; $3: ffprobe entries; $4: their values, joined
check_ffprobe() {
    local got
    got=$(ffprobe -v error -count_frames -select_streams v:0 \
          -show_entries "$3" -of csv=p=0 "$2" 2>&1 | tr -d '\n' | tr -d ' ') ||
        true                  # its message is in $got, and fails the check
    if [ "$got" = "$4" ]; then
        echo "  PASS: $1"
    else
        echo "  FAIL: $1 ($got)"
        fail=1
    fi
}

# $1: file; the mean luma of each picture, as coded (no range conversion).
luma() {
    ffmpeg -v quiet -i "$1" -map 0:v:0 -vf \
        "extractplanes=y,signalstats,metadata=print:key=lavfi.signalstats.YAVG:file=-" \
        -f null - | sed -n 's/.*YAVG=//p'
}

check() {
    if grep -aq "$2" "$LOG"; then
        echo "  PASS: $1"
    else
        echo "  FAIL: $1"
        fail=1
    fi
}

# Wait for the login prompt, then a little longer for the DHCP client.
for _ in $(seq "$TIMEOUT"); do
    grep -aq 'login:' "$LOG" 2>/dev/null && break
    kill -0 $QPID 2>/dev/null || break
    sleep 1
done
for _ in $(seq 20); do
    grep -aq 'lease of' "$LOG" 2>/dev/null && break
    sleep 1
done
kill $QPID 2>/dev/null || true
wait $QPID 2>/dev/null || true

echo "$SOC on $MACHINE, $KVER:"
check "kernel up" 'Linux version'
check "OpenIPC userland" 'Welcome to OpenIPC'
check "login prompt" 'login:'
check "DHCP lease over the GMAC" 'lease of 10.0.2.15'
if [ $MAJESTIC -eq 1 ]; then
    check "load_fullhan found the GC2053" 'Writing gc2053 to U-Boot ENV'
fi
# A JFFS2 node starts 0x1985 (little-endian) at a 4-byte boundary.
if python3 - "$IMG" "$DATA" <<'EOF'
import sys
d = open(sys.argv[1], 'rb').read()[int(sys.argv[2]):]
sys.exit(0 if any(d[i:i + 2] == b'\x85\x19' for i in range(0, len(d), 4))
         else 1)
EOF
then
    echo "  PASS: JFFS2 overlay written back to rootfs_data"
else
    echo "  FAIL: JFFS2 overlay written back to rootfs_data"
    fail=1
fi
if [ $fail -ne 0 ]; then
    echo "--- serial log (tail) ---"
    tail -40 "$LOG"
fi

if [ $MAJESTIC -eq 1 ]; then
    MLOG=$WORK/majestic.log
    make_image "$IMG"
    # rootfs_data carries the script, then what the guest fetched.
    cat > "$WORK/test.sh" <<'EOF'
export PATH=/sbin:/bin:/usr/sbin:/usr/bin
mount -t proc p /proc; mount -t sysfs s /sys; mount -t tmpfs r /run
mkdir /tmp/u /tmp/w
mount -t overlay -o lowerdir=/etc,upperdir=/tmp/u,workdir=/tmp/w o /etc
ifconfig lo up
find /sys/devices -name modalias -exec cat {} + | sort -u | xargs modprobe -qa
cli -s .video0.size 1920x1080
cli -s .video0.codec h264
cli -s .jpeg.enabled true
majestic -s > /tmp/m.log 2>&1 &
# A hundred pictures, not the first: auto exposure starts from black and takes
# up to about thirty to settle, and a snapshot from before that is not like
# the video after it.
i=0
while [ $i -lt 40 ] && ! grep -q ' [1-9][0-9][0-9][0-9]* pictures' /proc/driver/vpu; do
    sleep 1; i=$((i + 1))
done
curl -s -m 20 -o /tmp/i.jpg http://127.0.0.1/image.jpg
curl -s -m 10 -o /tmp/v.mp4 http://127.0.0.1/video.mp4
sed 's/^/vpu: /' /proc/driver/vpu
grep -a ERROR /tmp/m.log
j=$(stat -c %s /tmp/i.jpg); v=$(stat -c %s /tmp/v.mp4)
{ printf 'FHMJ%10d%10d' $j $v; cat /tmp/i.jpg /tmp/v.mp4; } |
    dd of=/dev/mtdblock5 bs=65536 seek=1 2>/dev/null
sync
echo majestic-test-$((6 * 7))
sleep 600
EOF
    dd if="$WORK/test.sh" of="$IMG" bs=64k seek=$((DATA / 65536)) \
        conv=notrunc status=none
    SCRIPT="mount -t tmpfs t /tmp"
    SCRIPT="$SCRIPT; dd if=/dev/mtdblock5 of=/tmp/t.sh bs=$(stat -c %s "$WORK/test.sh") count=1"
    SCRIPT="$SCRIPT; sh /tmp/t.sh"
    APPEND="mem=$MEM console=ttyS0,115200 root=/dev/mtdblock3"
    APPEND="$APPEND rootfstype=squashfs"
    timeout "$TIMEOUT" "$QEMU" -M "$MACHINE,flash-file=$IMG" \
        -kernel "$KERNEL" -append "$APPEND init=/bin/sh -- -c \"$SCRIPT\"" \
        -display none -monitor none -serial "file:$MLOG" -nic none \
        </dev/null &
    QPID=$!
    for _ in $(seq "$TIMEOUT"); do
        grep -aq 'majestic-test-42' "$MLOG" 2>/dev/null && break
        kill -0 $QPID 2>/dev/null || break
        sleep 1
    done
    kill $QPID 2>/dev/null || true
    wait $QPID 2>/dev/null || true
    LOG=$MLOG
    before=$fail
    fail=0
    echo "$SOC majestic (fh_media on fh-csi, fh-isp, fh-pae, fh-jpeg):"
    check "1920x1080 pictures from the sensor" \
        'vpu: input: 1920x1080, running, [1-9]'
    if python3 - "$IMG" "$WORK" "$DATA" <<'EOF'
import sys
d = open(sys.argv[1], 'rb').read()[int(sys.argv[3]) + 0x10000:]
if d[:4] != b'FHMJ':
    sys.exit(1)
j, v = int(d[4:14]), int(d[14:24])
jpg, mp4 = d[24:24 + j], d[24 + j:24 + j + v]
if len(mp4) != v or jpg[:2] != b'\xff\xd8' or jpg[-2:] != b'\xff\xd9' or \
        mp4[4:8] != b'ftyp':
    sys.exit(1)
# curl stops on time, not between fragments: leave out a last fragment that
# is not all there, and only that. A size that is no box's is corruption.
at = end = 0
while at + 8 <= len(mp4):
    size, kind = int.from_bytes(mp4[at:at + 4], 'big'), mp4[at + 4:at + 8]
    if size < 8 or kind not in (b'ftyp', b'moov', b'moof', b'mdat'):
        sys.exit('box %r of %d bytes at %d' % (kind, size, at))
    at += size
    if kind != b'moof' and at <= len(mp4):
        end = at
open(sys.argv[2] + '/out.jpg', 'wb').write(jpg)
open(sys.argv[2] + '/out.mp4', 'wb').write(mp4[:end])
EOF
    then
        echo "  PASS: /image.jpg and /video.mp4 fetched (lengths, markers)"
        if command -v ffprobe >/dev/null; then
            check_ffprobe "/image.jpg: a 1920x1080 JPEG" "$WORK/out.jpg" \
                stream=codec_name,width,height 'mjpeg,1920,1080'
            check_ffprobe "/video.mp4: 1920x1080 H.264" "$WORK/out.mp4" \
                stream=codec_name,width,height 'h264,1920,1080'
            # Decode all of it; nothing may be reported on the way. ffprobe
            # and not ffmpeg -f null, whose muxer complains of real-time
            # timestamps that round to the same tick.
            n=$(ffprobe -v error -count_frames -select_streams v:0 \
                -show_entries stream=nb_read_frames -of csv=p=0 \
                "$WORK/out.mp4" 2>"$WORK/ffmpeg.err" | tr -dc 0-9) || true
            if [ "${n:-0}" -ge 25 ] && [ ! -s "$WORK/ffmpeg.err" ]; then
                echo "  PASS: /video.mp4 decodes clean, $n pictures"
            else
                echo "  FAIL: /video.mp4 decodes clean, ${n:-0} pictures"
                head -5 "$WORK/ffmpeg.err"
                fail=1
            fi
            # Damaged CABAC often decodes without a word, to other pictures.
            y=$(luma "$WORK/out.jpg")
            if luma "$WORK/out.mp4" | awk -v y="${y:-0}" '
                    { n++; d = $1 - y; if (d < -4 || d > 4) bad++ }
                    END { exit !(n >= 25 && y > 20 && !bad) }'; then
                echo "  PASS: each picture's mean luma near the snapshot's, $y"
            else
                echo "  FAIL: each picture's mean luma near the snapshot's, $y"
                fail=1
            fi
        else
            echo "  SKIP: decoding them (no ffprobe on this host)"
        fi
    else
        echo "  FAIL: /image.jpg and /video.mp4 fetched (lengths, markers)"
        fail=1
    fi
    if [ $fail -ne 0 ]; then
        echo "--- majestic serial log (tail) ---"
        tail -40 "$MLOG"
    fi
    fail=$((fail | before))
fi
exit $fail
