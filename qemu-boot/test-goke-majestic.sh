#!/bin/bash
# majestic on the GK7102C twin: OpenIPC's gk7102ca lite release booted the
# way a camera boots it -- its own U-Boot (u-boot-gk7102s-nor.bin, the S
# die's), load_goke, the vendor's hal / media / sensor modules and libadi,
# its majestic or one given with --majestic -- on the gk7102s machine as a
# GK7102C-A (chip=gk7102c-a: the id firmware 7114, gk_fw_7102c_a.bin,
# requires) with the OV9732 the EYEPLUS pan/tilt carries.  gk-dsp stands in
# for the DSP firmware and encodes what majestic asks for
# (docs/goke-gk710x.md, "DSP").
#
# The NOR is laid out as OpenIPC's split release is flashed: U-Boot at 0, its
# env at 0x40000, and firmware.bin from 0x50000 -- the uImage, padded to
# 64 KiB, then the SquashFS, which the kernel finds after itself (mtdsplit;
# general/scripts/post-image-split.sh in OpenIPC/firmware).  The chip holds
# each 32-bit word byte-swapped, so the image is written so.
#
# What changes in the root: /etc/majestic.yaml, root's password (an
# unclaimed camera streams nothing), a creditable seedrng seed (the machine
# gathers no entropy), and rc.local copying majestic's lines from syslog to
# the console.
#
# The checks, from outside:
#   - majestic starts its SDK (no "Cannot start SDK"), twice: it is restarted
#     once it has streamed, and what follows is checked on the second start;
#   - both RTSP streams decode 50 pictures with no error-level output;
#   - /image.jpg is a JPEG of the main stream's size;
#   - --osd (OpenIPC/majestic#491): with the time on overlay 0 and a text
#     on overlay 1, majestic lays each out on every stream and the DSP is
#     told so (gk-dsp's debug log); a snapshot shows bright text inside
#     each area majestic reports, against the same columns outside it (the
#     moving bar of the test picture is in both); and the time's text
#     changes between two snapshots two seconds apart.  gk7102ca carries
#     the font (majestic-fonts) from the 20 Dec 2026 nightly; on an older
#     image --osd installs the firmware's own OpenIPCMono-Regular.ttf in
#     the root first.
#
#   bash qemu-boot/test-goke-majestic.sh [--majestic BIN] [--work DIR]
#       [--qemu PATH] [--timeout SECS] [--osd] [--keep] [--shell]
set -euo pipefail

HERE=$(cd "$(dirname "$0")" && pwd)
QEMU=$HERE/../qemu-src/build/qemu-system-arm
SOC=gk7102ca
REL=https://github.com/OpenIPC/firmware/releases/download/latest
FONT=https://raw.githubusercontent.com/OpenIPC/firmware/master/general/package/majestic-fonts/files/OpenIPCMono-Regular.ttf
BIN=
WORK=
TIMEOUT=300
OSD=
KEEP=
SHELL_MODE=
while [ $# -gt 0 ]; do
    case "$1" in
        --majestic) BIN=$(realpath "$2"); shift 2 ;;
        --work) WORK=$2; shift 2 ;;
        --qemu) QEMU=$2; shift 2 ;;
        --timeout) TIMEOUT=$2; shift 2 ;;
        --osd) OSD=1; shift ;;
        --keep) KEEP=1; shift ;;
        --shell) SHELL_MODE=1; shift ;;
        *) echo "unknown option $1" >&2; exit 2 ;;
    esac
done

WORK=${WORK:-$(mktemp -d)}
mkdir -p "$WORK"
WORK=$(cd "$WORK" && pwd)
if [ ! -f "$WORK/uImage.$SOC" ] || [ ! -f "$WORK/rootfs.squashfs.$SOC" ]; then
    bash "$HERE/fetch-openipc-lite.sh" $SOC "$WORK"
fi
[ -f "$WORK/u-boot.bin" ] ||
    curl -fsSL --retry 3 -o "$WORK/u-boot.bin" "$REL/u-boot-gk7102s-nor.bin"

RFS=$WORK/rfs
rm -rf "${RFS:?}"
unsquashfs -q -d "$RFS" "$WORK/rootfs.squashfs.$SOC" >/dev/null
if [ -n "$BIN" ]; then
    cp "$BIN" "$RFS/usr/bin/majestic"
    chmod 755 "$RFS/usr/bin/majestic"
fi
OSD_YAML="osd:
  enabled: false"
if [ -n "$OSD" ]; then
    OSD_YAML="osd:
  enabled: true
  template: '%d.%m.%Y %H:%M:%S'
  overlays:
    1:
      template: 'GOKE TWIN'
      anchor: bottom-right"
    if [ ! -e "$RFS/usr/share/fonts/truetype/UbuntuMono-Regular.ttf" ]; then
        mkdir -p "$RFS/usr/share/fonts/truetype"
        curl -fsSL --retry 3 -o "$RFS/usr/share/fonts/truetype/OpenIPCMono-Regular.ttf" "$FONT"
        ln -sf OpenIPCMono-Regular.ttf "$RFS/usr/share/fonts/truetype/UbuntuMono-Regular.ttf"
    fi
fi
cat > "$RFS/etc/majestic.yaml" <<YAML
system:
  logLevel: debug
video0:
  enabled: true
  codec: h264
video1:
  enabled: true
  codec: h264
  size: 640x360
jpeg:
  enabled: true
$OSD_YAML
YAML
sed -i "s|^root:[^:]*:|root:$(openssl passwd -1 12345):|" "$RFS/etc/shadow"
head -c 512 /dev/urandom > "$RFS/etc/twin-seed"
cat > "$RFS/etc/init.d/S00twin" <<'INIT'
#!/bin/sh
[ "$1" = start ] || exit 0
mkdir -p /var/lib/seedrng
cp /etc/twin-seed /var/lib/seedrng/seed.credit
INIT
chmod 755 "$RFS/etc/init.d/S00twin"
sed -i 's#^exit 0$#logread -f | grep -E "majestic" > /dev/console 2>\&1 \&\nexit 0#' "$RFS/etc/rc.local"
grep -q '^logread -f' "$RFS/etc/rc.local" || { echo "rc.local: no exit 0 to insert before" >&2; exit 1; }
# once it has streamed, majestic is started a second time (see AGAIN)
cat > "$RFS/etc/init.d/S99again" <<'INIT'
#!/bin/sh
[ "$1" = start ] || exit 0
{
    until logread | grep -q "first picture"; do sleep 1; done
    sleep 3
    /etc/init.d/S95majestic restart
    until [ "$(logread | grep -c "RTSP server started")" -ge 2 ]; do sleep 1; done
    echo "twin: second start" > /dev/console
} > /dev/null 2>&1 &
INIT
chmod 755 "$RFS/etc/init.d/S99again"
mksquashfs "$RFS" "$WORK/root.sq" -comp xz -noappend -quiet -all-root >/dev/null
[ -n "$KEEP" ] || rm -rf "${RFS:?}"

python3 - "$WORK/nor.bin" "$WORK/u-boot.bin" "$WORK/uImage.$SOC" "$WORK/root.sq" <<'PY'
import sys
nor, uboot, kernel, root = sys.argv[1:5]
img = bytearray(b'\xff' * (8 << 20))
u, k, r = (open(p, 'rb').read() for p in (uboot, kernel, root))
assert len(u) <= 256 << 10, 'U-Boot does not fit its 256 KiB'
img[:len(u)] = u
# firmware.bin: the uImage, then the SquashFS on the next 64 KiB
at = 0x50000 + -(-len(k) // 0x10000) * 0x10000
assert at + len(r) <= len(img), 'firmware.bin does not fit the 8 MiB NOR'
img[0x50000:0x50000 + len(k)] = k
img[at:at + len(r)] = r
# the chip's own byte order: every 32-bit word swapped (gk-sflash.c)
open(nor, 'wb').write(b''.join(bytes(img[i:i + 4])[::-1]
                               for i in range(0, len(img), 4)))
PY

read -r RTSP HTTP <<< "$(python3 -c '
import socket
s = [socket.socket() for _ in range(2)]
for x in s: x.bind(("127.0.0.1", 0))
print(*(x.getsockname()[1] for x in s))')"
echo "$RTSP $HTTP" > "$WORK/ports"
CON=$WORK/console.log
DSP=$WORK/dsp.log
: > "$CON"
SERIAL=(-chardev "file,id=con,path=$CON" -serial chardev:con)
[ -n "$SHELL_MODE" ] && SERIAL=(-chardev "socket,id=con,path=$WORK/console.sock,server=on,wait=off,logfile=$CON" -serial chardev:con)
"$QEMU" -M gk7102s,flash-file="$WORK/nor.bin",sensor=ov9732,chip=gk7102c-a \
    -global gk-dsp.debug=on \
    -d guest_errors,unimp -D "$WORK/qemu.log" \
    -display none "${SERIAL[@]}" -monitor none \
    -nic user,restrict=on,hostfwd=tcp:127.0.0.1:$RTSP-:554,hostfwd=tcp:127.0.0.1:$HTTP-:80 \
    </dev/null 2>"$DSP" &
QPID=$!
if [ -n "$SHELL_MODE" ]; then
    echo "twin running (pid $QPID): console $WORK/console.sock, rtsp $RTSP, http $HTTP"
    exit 0
fi
trap 'kill $QPID 2>/dev/null' EXIT

waitfor() {     # waitfor PATTERN SECONDS
    for _ in $(seq "$2"); do
        grep -aq -E "$1" "$CON" && return 0
        kill -0 $QPID 2>/dev/null || return 1
        sleep 1
    done
    return 1
}
fail=0
check() {       # check DESCRIPTION COMMAND...
    local what=$1
    shift
    if "$@"; then echo "  PASS: $what"; else echo "  FAIL: $what"; fail=1; fi
}
URL=rtsp://root:12345@127.0.0.1:$RTSP
decodes() {     # decodes STREAM: 50 pictures, nothing at error level
    local out rc=0 n err
    out=$(timeout -k 10 180 ffmpeg -nostdin -v error -progress pipe:1 \
        -rtsp_transport tcp -allowed_media_types video -i "$URL/$1" \
        -frames:v 50 -f null - 2>"$WORK/ffmpeg.err") || rc=$?
    n=$(printf '%s\n' "$out" | sed -n 's/^frame=//p' | tail -1)
    err=$(grep -vE 'non monotonically increasing dts|Last message repeated' "$WORK/ffmpeg.err" || true)
    [ -z "$err" ] || echo "$err" | head -3
    if [ "$rc" != 0 ] || [ -n "$err" ] || [ "${n:-0}" -lt 50 ]; then
        echo "    ($1: ffmpeg exit $rc, ${n:-0} pictures)"
        return 1
    fi
}
snap() {        # snap FILE: /image.jpg
    curl -sf -m 60 -u root:12345 -o "$1" "http://127.0.0.1:$HTTP/image.jpg"
}
snapshot() {    # a JPEG of the main stream's size
    local got
    snap "$WORK/snap.jpg" || return 1
    got=$(file "$WORK/snap.jpg" | grep -o 'JPEG image data.*' |
        grep -oE '[0-9]+x[0-9]+' | tail -1)
    [ "$got" = 1280x720 ] || { echo "    (/image.jpg: '${got:-not a JPEG}')"; return 1; }
}
# gray FILE: the picture as 8-bit luma, 1280 x 720, raw
gray() {
    ffmpeg -nostdin -v error -y -i "$1" -f rawvideo -pix_fmt gray "$1.y"
}
# osd_laid N: majestic laid overlay N out on the main, sub and snapshot
# streams, and the DSP was given an area that size and place for each
osd_laid() {
    local s line wh xy
    for s in 0 1 2; do
        line=$(grep -aoE "goke: OSD $1 on stream $s: [0-9]+x[0-9]+ at [0-9]+,[0-9]+" "$CON" | tail -1)
        [ -n "$line" ] || { echo "    (no OSD $1 on stream $s)"; return 1; }
        wh=${line##*: }; wh=${wh%% *}; xy=${line##* }
        grep -q "gk-dsp: osd s$s area .* $wh at $xy " "$DSP" ||
            { echo "    (stream $s: the DSP was not given $wh at $xy)"; return 1; }
    done
}
# osd_drawn N: in the snapshot, overlay N's area holds bright text the same
# columns outside it do not (the test picture's moving bar is in both)
osd_drawn() {
    local line
    line=$(grep -aoE "goke: OSD $1 on stream 2: [0-9]+x[0-9]+ at [0-9]+,[0-9]+" "$CON" | tail -1)
    [ -n "$line" ] || return 1
    python3 - "$WORK/snap.jpg.y" "$line" <<'PY'
import re, sys
w, h, x, y = map(int, re.search(r'(\d+)x(\d+) at (\d+),(\d+)', sys.argv[2]).groups())
p = open(sys.argv[1], 'rb').read()
W, H = 1280, 720
def bright(y0):
    return sum(1 for r in range(y0, y0 + h) for c in range(x, x + w)
               if 0 <= r < H and p[r * W + c] > 225)
other = y + h + 8 if y + 2 * h + 8 <= H else y - h - 8
inside, outside = bright(y), bright(other)
print('    (area %dx%d at %d,%d: %d bright pixels, %d outside)' % (w, h, x, y, inside, outside))
sys.exit(0 if inside > outside + 150 else 1)
PY
}
# time_ticks: overlay 0's text changes between two snapshots 2 s apart --
# which of its pixels are bright (the moving bar, under the area's plate,
# never is)
time_ticks() {
    local line
    line=$(grep -aoE "goke: OSD 0 on stream 2: [0-9]+x[0-9]+ at [0-9]+,[0-9]+" "$CON" | tail -1)
    [ -n "$line" ] || return 1
    snap "$WORK/snap2.jpg" && gray "$WORK/snap2.jpg" || return 1
    python3 - "$WORK/snap.jpg.y" "$WORK/snap2.jpg.y" "$line" <<'PY'
import re, sys
w, h, x, y = map(int, re.search(r'(\d+)x(\d+) at (\d+),(\d+)', sys.argv[3]).groups())
a, b = open(sys.argv[1], 'rb').read(), open(sys.argv[2], 'rb').read()
W = 1280
n = sum(1 for r in range(y, y + h) for c in range(x, x + w)
        if (a[r * W + c] > 225) != (b[r * W + c] > 225))
print('    (time area: %d text pixels changed)' % n)
sys.exit(0 if n > 30 else 1)
PY
}

echo "== majestic on the GK7102C twin${OSD:+, OSD}"
if ! waitfor "RTSP server started|Cannot start SDK" "$TIMEOUT"; then
    echo "  FAIL: majestic did not come up in ${TIMEOUT}s"
    tail -20 "$CON"
    exit 1
fi
# AGAIN: media.ko has the DSP go idle first, and the checks run on this start
if ! waitfor "twin: second start|Cannot start SDK" "$TIMEOUT"; then
    echo "  FAIL: majestic did not come up a second time in ${TIMEOUT}s"
    tail -20 "$CON"
    exit 1
fi
check "majestic starts its SDK" bash -c "! grep -aq 'Cannot start SDK' '$CON'"
check "main stream decodes" decodes stream=0
check "sub stream decodes" decodes stream=1
check "/image.jpg is a 1280x720 JPEG" snapshot
if [ -n "$OSD" ]; then
    check "OSD 0 laid out on every stream" osd_laid 0
    check "OSD 1 laid out on every stream" osd_laid 1
    gray "$WORK/snap.jpg" || fail=1
    check "the time is drawn in its area" osd_drawn 0
    check "the text is drawn in its area" osd_drawn 1
    sleep 2
    check "the time ticks" time_ticks
fi
[ "$fail" = 0 ] && echo "== PASS" || echo "== FAIL ($WORK)"
exit "$fail"
