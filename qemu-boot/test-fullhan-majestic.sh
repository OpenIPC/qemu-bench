#!/bin/bash
# majestic on the FH8852V200 twin: OpenIPC's lite release booted the way a
# camera boots it -- its own load_fullhan, the vendor's media modules and
# SDK libraries, its majestic or one given with --majestic -- and checked
# from outside, the way an owner would see it.
#
# OpenIPC publishes no Fullhan U-Boot, so the kernel is booted with -kernel
# and its root is the SquashFS on a synthetic 8 MiB NOR laid out the OpenIPC
# way (test-fullhan-boot.sh): 256k(boot),64k(env),2048k(kernel),
# 5120k(rootfs),-(rootfs_data).  mem=32M is what U-Boot gives FH885xV200
# (the firmware's load_fullhan sizes the media pool from it).
#
# What changes in the root: /etc/majestic.yaml, root's password (an
# unclaimed camera streams nothing), a creditable seedrng seed (the machine
# gathers no entropy, and getrandom() would hold majestic), and rc.local
# copying majestic's own lines from syslog to the console.
#
# The checks, from outside:
#   - majestic starts its SDK (no "Cannot start SDK");
#   - both RTSP streams decode 50 pictures with no error-level output, and
#     /image.jpg is a JPEG of the main stream's size;
#   - --night-adc: majestic reads the light from the SADC (channel 0, the
#     wiring in OpenIPC/majestic#411: higher is brighter, in mV, thresholds
#     320 / 1400) -- /metrics night_adc_raw follows what qom-set puts on
#     /machine/sadc ch0, the camera goes to night in the dark, holds in the
#     dead band either way and comes back in the light;
#   - --audio: /audio.pcm carries fh-xbus's 1 kHz tone, a 2 s 440 Hz clip
#     POSTed to /play_audio comes out in the speaker's wav, and the
#     amplifier's pin (audio.speakerPin 4, OpenIPC/majestic#410) is driven
#     high while it plays and dropped after speakerPinHoldMs.
#   - --detect: object detection on the ARC's human detector (fh-xbus's
#     module 0x0109, OpenIPC/majestic#479), with a stand-in model at the
#     path majestic reads by default: majestic loads it and settles on the
#     body model, the ARC is handed the scaler's real picture (its mean luma,
#     hd-luma, is not 0), a person qom-set on /machine/xbus hd-boxes reaches
#     /api/v1/analytics as a human box where it was put, and goes when it is
#     cleared.  The stand-in sits in /etc/majestic under the stock name,
#     model_human_<id>.bin, and carries the id where the stock files do (a
#     little-endian u32 at 0x10), the id the twin installs it as (--hd-model
#     ID, fh-xbus hd-model; 86185770 is "body 2"), and the detector is
#     made in mode 1 (fh-xbus hd-mode).  The SDK's "YS" person models
#     (89724714, 91952938, 93787946) are refused before the ARC is asked
#     -- in their mode 2 an FH8856V200's ARC corrupted the main stream
#     until a reboot -- so with one of those ids the checks are that
#     majestic says why, detection reports the reason, and no detector is
#     ever made (hd-mode stays 0).  --model-file-id ID writes
#     another id into the file: the camera then asks for a model the ARC was
#     not given and, as on a camera, nobody is ever found
#     (OpenIPC/majestic#479); the person checks are expected to fail then.
#
#   bash qemu-boot/test-fullhan-majestic.sh [--majestic BIN] [--work DIR]
#       [--qemu PATH] [--timeout SECS] [--keep] [--shell] [--audio]
#       [--night-adc] [--detect] [--hd-model ID] [--model-file-id ID]
#       [--overlay DIR] [--rclocal CMD] [--mem MB]
#       [--sensor NAME] [--machine NAME] [--lamp-gpio N] [--ircut-gpio N]
#
# --mem gives the kernel MB of the DDR (mem=MB), 32 by default, as
# OpenIPC's U-Boot does; load_fullhan sizes the media pool from it.
#
# --machine boots the same fh8852v200 image on another FH885xV200 machine:
# fh8856v200 is the 128 MB part (a Vatilon PB4, OpenIPC/majestic#451), where
# mem=36 leaves room for the vendor's 90 MB pool.
#
# The harness stands in for U-Boot: the NOR's env partition holds bootargs
# (with that mem=), each boot takes its command line from there, and a
# reboot from the guest boots again with whatever the guest left in it
# (fw_setenv) -- the way load_fullhan's own mem= change takes effect on a
# camera. A twin that reboots three times is a reboot loop, and fails.
#
# --sensor puts that sensor on I2C 0 (the machine's sensor=) and names it in
# U-Boot's sensor variable, as a camera's customizer.sh does; majestic then
# loads /usr/lib/sensors/libNAME_mipi.so.  The image's own gc4653 by default.
#
# --lamp-gpio and --ircut-gpio wire those pads to the scene (the machine's
# lamp-gpio= and ircut-gpio=): the IR lamp lights it, and the filter out lets
# its infrared in -- for a night the picture decides (nightMode.backlightPin,
# irCutPin1 on one pad).  Unwired by default.
#
# --overlay copies DIR over the root before it is packed; --rclocal adds a
# command to rc.local, its output on the console (a probe run by hand).
#
# --shell leaves the twin running after boot, with the console on a unix
# socket ($WORK/console.sock) and the monitor on $WORK/mon.sock, for work
# by hand; nothing is checked.  A unix socket's path is limited to 107
# bytes, and QEMU refuses a longer one, so under a deeper $WORK both go in a
# short directory of their own instead; the harness says where, and writes
# it to $WORK/sockets.
set -euo pipefail

HERE=$(cd "$(dirname "$0")" && pwd)
QEMU=$HERE/../qemu-src/build/qemu-system-arm
SOC=fh8852v200
BIN=
WORK=
TIMEOUT=300
KEEP=
SHELL_MODE=
AUDIO=false
NIGHT_ADC=
DETECT=
HD_MODEL=73733930
FILE_ID=
OVERLAY=
RCLOCAL=
MEM=32
LAMP_GPIO=
IRCUT_GPIO=
SENSOR=
MACHINE=
while [ $# -gt 0 ]; do
    case "$1" in
        --majestic) BIN=$(realpath "$2"); shift 2 ;;
        --work) WORK=$2; shift 2 ;;
        --qemu) QEMU=$2; shift 2 ;;
        --timeout) TIMEOUT=$2; shift 2 ;;
        --keep) KEEP=1; shift ;;
        --shell) SHELL_MODE=1; shift ;;
        --audio) AUDIO=true; shift ;;
        --night-adc) NIGHT_ADC=1; shift ;;
        --detect) DETECT=1; shift ;;
        --hd-model) HD_MODEL=$2; shift 2 ;;
        --model-file-id) FILE_ID=$2; shift 2 ;;
        --overlay) OVERLAY=$(realpath "$2"); shift 2 ;;
        --rclocal) RCLOCAL=$2; shift 2 ;;
        --mem) MEM=$2; shift 2 ;;
        --lamp-gpio) LAMP_GPIO=$2; shift 2 ;;
        --ircut-gpio) IRCUT_GPIO=$2; shift 2 ;;
        --sensor) SENSOR=$2; shift 2 ;;
        --machine) MACHINE=$2; shift 2 ;;
        *) echo "unknown option $1" >&2; exit 2 ;;
    esac
done
# The FH885xV200 machines, the ones this image boots on (qemu-src/hw/arm/
# fullhan.c); anything else, a comma included, would reach -M as written.
case ${MACHINE:-$SOC} in
    fh8852v200|fh8856v200|fh8858v200) ;;
    *) echo "--machine: ${MACHINE} is not an FH885xV200 machine" \
           "(fh8852v200, fh8856v200, fh8858v200)" >&2; exit 2 ;;
esac

WORK=${WORK:-$(mktemp -d)}
mkdir -p "$WORK"
WORK=$(cd "$WORK" && pwd)
if [ ! -f "$WORK/uImage.$SOC" ] || [ ! -f "$WORK/rootfs.squashfs.$SOC" ]; then
    bash "$HERE/fetch-openipc-lite.sh" $SOC "$WORK"
fi

RFS=$WORK/rfs
rm -rf "${RFS:?}"
unsquashfs -q -d "$RFS" "$WORK/rootfs.squashfs.$SOC" >/dev/null
if [ -n "$BIN" ]; then
    cp "$BIN" "$RFS/usr/bin/majestic"
    chmod 755 "$RFS/usr/bin/majestic"
fi
NIGHT=
if [ -n "$NIGHT_ADC" ]; then
    NIGHT="nightMode:
  lightMonitor: true
  monitorDelay: 1
  autoNightDelay: 5
  autoDayDelay: 5
  adcReadout: true
  adcInvert: true
  adcChannel: 0
  minThreshold: 320
  maxThreshold: 1400"
fi
OBJECTS=
if [ -n "$DETECT" ]; then
    OBJECTS="objectDetect:
  enabled: true
  debug: true
motionDetect:
  enabled: true
  debug: true"
    # the vendor's models are 200772 bytes; this one's bytes mean nothing to
    # the twin, which only reads them where the ARC would
    mkdir -p "$RFS/etc/majestic"
    python3 - "$RFS/etc/majestic/model_human_$HD_MODEL.bin" "${FILE_ID:-$HD_MODEL}" <<'PY'
import struct, sys
head = b'person'.ljust(0x10, b'\0') + struct.pack('<I', int(sys.argv[2]))
open(sys.argv[1], 'wb').write(head.ljust(200772, b'\0'))
PY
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
audio:
  enabled: $AUDIO
  outputEnabled: $AUDIO
  srate: 8000
  speakerPin: 4
  speakerPinHoldMs: 2000
$NIGHT
$OBJECTS
YAML
# claimed: an unclaimed camera streams nothing
sed -i "s|^root:[^:]*:|root:$(openssl passwd -1 12345):|" "$RFS/etc/shadow"
# a creditable seed: the machine gathers no entropy of its own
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
# rclocal_add FILE: FILE's lines into rc.local, before its exit 0
rclocal_add() {
    awk -v f="$1" '/^exit 0$/ { while ((getline l < f) > 0) print l } { print }' \
        "$RFS/etc/rc.local" > "$WORK/rc.local.new" &&
        grep -qxF "$(head -1 "$1")" "$WORK/rc.local.new" &&
        cat "$WORK/rc.local.new" > "$RFS/etc/rc.local" ||
        { echo "rc.local: $1 not added" >&2; exit 1; }
}
# isp.ko's count of the times it reset the ISP, every 10 s: it resets on
# interrupts out of the hardware's order, which only a model gets wrong
cat > "$WORK/isp-resets.line" <<'LINE'
[ -r /proc/driver/isp ] && (while sleep 10; do echo "twin-isp-resets $(sed -n 's/.*Soft Reset Total Count:[^0-9]*//p' /proc/driver/isp | head -1)"; done > /dev/console 2>&1 &)
LINE
rclocal_add "$WORK/isp-resets.line"
[ -z "$OVERLAY" ] || cp -a "$OVERLAY"/. "$RFS"/
if [ -n "$RCLOCAL" ]; then
    printf '%s\n' "$RCLOCAL > /dev/console 2>&1" > "$WORK/rclocal.line"
    rclocal_add "$WORK/rclocal.line"
fi
mksquashfs "$RFS" "$WORK/root.sq" -comp xz -noappend -quiet -all-root >/dev/null
[ -n "$KEEP" ] || rm -rf "${RFS:?}"

BOOTARGS="mem=${MEM}M console=ttyS0,115200 panic=20 root=/dev/mtdblock3 rootfstype=squashfs init=/init mtdparts=spi0.0:256k(boot),64k(env),2048k(kernel),5120k(rootfs),-(rootfs_data)"
python3 - "$WORK/nor.bin" "$WORK/uImage.$SOC" "$WORK/root.sq" "$BOOTARGS" "$SENSOR" <<'PY'
import struct, sys, zlib
nor, kernel, root, bootargs, sensor = sys.argv[1:6]
img = bytearray(b'\xff' * (8 << 20))
for path, off, room in ((kernel, 0x50000, 2048 << 10),
                        (root, 0x250000, 5120 << 10)):
    data = open(path, 'rb').read()
    assert len(data) <= room, path + ' does not fit'
    img[off:off + len(data)] = data
env = ('bootargs=' + bootargs).encode() + b'\0'
if sensor:
    env += ('sensor=' + sensor).encode() + b'\0'
env += b'\0' * (0x10000 - 4 - len(env))
img[0x40000:0x50000] = struct.pack('<I', zlib.crc32(env)) + env
open(nor, 'wb').write(img)
PY

read -r RTSP HTTP <<< "$(python3 -c '
import socket
s = [socket.socket() for _ in range(2)]
for x in s: x.bind(("127.0.0.1", 0))
print(*(x.getsockname()[1] for x in s))')"
echo "$RTSP $HTTP" > "$WORK/ports"
CON=$WORK/console.log
SOCKS=$WORK
# sun_path holds 107 bytes and a NUL; bytes, not characters, so a path in a
# multibyte locale is measured as the kernel will measure it
if [ "$(printf %s "$WORK/console.sock" | LC_ALL=C wc -c)" -gt 107 ]; then
    SOCKS=$(mktemp -d /tmp/fhtwin.XXXXXX)
fi
# drop_socks: the short directory, once nothing is listening there
drop_socks() {
    [ "$SOCKS" = "$WORK" ] && return
    rm -f "${SOCKS:?}"/console.sock "${SOCKS:?}"/mon.sock
    rmdir "${SOCKS:?}" 2>/dev/null || true
}
echo "$SOCKS" > "$WORK/sockets"
MON=$SOCKS/mon.sock
: > "$CON"
rm -f "$WORK/speaker.wav" "$WORK/veu-jobs.log"
mkdir -p "$WORK/dump"
# Every boot appends to the one console log.
SERIAL=(-chardev "file,id=con,path=$CON,append=on" -serial chardev:con)
[ -n "$SHELL_MODE" ] && SERIAL=(-chardev "socket,id=con,path=$SOCKS/console.sock,server=on,wait=off,logfile=$CON,logappend=on" -serial chardev:con)

# uboot_bootargs: the bootargs in the NOR's env partition, as U-Boot reads
# them; the default ones when the CRC does not hold.
uboot_bootargs() {
    python3 - "$WORK/nor.bin" "$BOOTARGS" <<'PY'
import struct, sys, zlib
img = open(sys.argv[1], 'rb').read()[0x40000:0x50000]
crc, env = struct.unpack('<I', img[:4])[0], img[4:]
args = sys.argv[2]
if zlib.crc32(env) == crc:
    for kv in env.split(b'\0'):
        if kv.startswith(b'bootargs='):
            args = kv[9:].decode()
print(args)
PY
}

# mon COMMAND: one HMP command; its answer on stdout
mon() {
    python3 - "$MON" "$1" <<'PY'
import socket, sys, time
s = socket.socket(socket.AF_UNIX)
for _ in range(100):        # QEMU may not have made the socket yet
    try:
        s.connect(sys.argv[1])
        break
    except OSError:
        time.sleep(0.1)
time.sleep(0.2)
s.recv(65536)
s.sendall(sys.argv[2].encode() + b'\n')
time.sleep(0.5)
print(s.recv(65536).decode(errors='replace'))
PY
}
# boot: QEMU, booted again on every reboot the guest asks for, until it is
# stopped or has rebooted three times. -no-reboot makes a reboot an exit,
# but so is a SIGTERM, with the same status; a reboot is the exit whose boot
# ended with the kernel restarting on the console.
boot() {
    local n=0 qpid from
    trap 'kill $qpid 2>/dev/null; drop_socks; exit 0' TERM INT
    while :; do
        from=$(($(stat -c %s "$CON") + 1))
        echo "$from" > "$WORK/boot.from"
        "$QEMU" -M "${MACHINE:-$SOC},flash-file=$WORK/nor.bin${SENSOR:+,sensor=$SENSOR}${LAMP_GPIO:+,lamp-gpio=$LAMP_GPIO}${IRCUT_GPIO:+,ircut-gpio=$IRCUT_GPIO}" -no-reboot \
            -global fh-xbus.out-wav="$WORK/speaker.wav" \
            -global fh-xbus.hd-model="$HD_MODEL" \
            -global fh-v200-veu.dump-dir="$WORK/dump" \
            -global fh-v200-veu.job-log="$WORK/veu-jobs.log" \
            -d ${QEMU_D:-guest_errors,unimp} -D "$WORK/qemu.log" \
            -display none "${SERIAL[@]}" \
            -monitor unix:"$MON",server,nowait \
            -nic user,restrict=on,hostfwd=tcp:127.0.0.1:$RTSP-:554,hostfwd=tcp:127.0.0.1:$HTTP-:80 \
            -kernel "$WORK/uImage.$SOC" \
            -append "$(uboot_bootargs)" \
            </dev/null &
        qpid=$!
        echo "$qpid" > "$WORK/qemu.pid"
        # the light on the photocell does not change across a reboot
        if [ -s "$WORK/sadc.level" ]; then
            mon "qom-set /machine/sadc ch0 $(cat "$WORK/sadc.level")" >/dev/null
        fi
        wait "$qpid" || break
        grep -aqE "Restarting system|Rebooting in" <(tail -c +"$from" "$CON") || break
        n=$((n + 1))
        echo "$n" > "$WORK/reboots"
        if [ "$n" -ge 3 ]; then
            echo "twin: the guest rebooted $n times -- a reboot loop" >> "$CON"
            break
        fi
    done
    drop_socks
}
rm -f "$WORK/reboots" "$WORK/qemu.pid" "$WORK/sadc.level" "$WORK/boot.from"
boot &
QPID=$!
for _ in $(seq 50); do [ -s "$WORK/qemu.pid" ] && break; sleep 0.1; done
if [ -n "$SHELL_MODE" ]; then
    echo "twin running (pid $QPID): console $SOCKS/console.sock, monitor $MON, rtsp $RTSP, http $HTTP"
    exit 0
fi
trap 'kill $QPID $(cat "$WORK/qemu.pid") 2>/dev/null; drop_socks' EXIT

# thisboot: the console of the boot running now -- every boot appends to the
# one log, and a reboot's predecessor must neither pass nor fail a check
thisboot() { tail -c +"$(cat "$WORK/boot.from" 2>/dev/null || echo 1)" "$CON"; }
waitfor() {     # waitfor PATTERN SECONDS
    for _ in $(seq "$2"); do
        grep -aq -E "$1" <(thisboot) && return 0
        kill -0 $QPID 2>/dev/null || return 1
        sleep 1
    done
    return 1
}
pollfor() {     # pollfor SECONDS COMMAND...
    local t=$1
    shift
    for _ in $(seq "$t"); do
        "$@" && return 0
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
metric() {      # metric NAME: its value on /metrics
    curl -s -m 10 -u root:12345 "http://127.0.0.1:$HTTP/metrics" |
        sed -n "s/^$1 //p" | head -1
}
# decodes STREAM: 50 pictures by ffmpeg's own count, ffmpeg exiting 0 and
# saying nothing at error level (bar the RTP timestamps it complains about
# on any live stream); the video track only
decodes() {
    local out rc=0 n err
    out=$(timeout -k 10 180 ffmpeg -nostdin -v error -progress pipe:1 \
        -rtsp_transport tcp -allowed_media_types video -i "$URL/$1" \
        -frames:v 50 -f null - \
        2>"$WORK/ffmpeg.err") || rc=$?
    n=$(printf '%s\n' "$out" | sed -n 's/^frame=//p' | tail -1)
    err=$(grep -v 'non monotonically increasing dts' "$WORK/ffmpeg.err" || true)
    [ -z "$err" ] || echo "$err" | head -3
    if [ "$rc" != 0 ] || [ -n "$err" ] || [ "${n:-0}" -lt 50 ]; then
        echo "    ($1: ffmpeg exit $rc, ${n:-0} pictures)"
        return 1
    fi
}
# /image.jpg: a JPEG, and the main stream's size
snapshot() {
    local want got from=stream=0
    # on a small pool majestic may take snapshots from the sub stream to make
    # room (the OSD, object detection) and says so; they are its size then
    grep -aq "snapshots come from the sub stream" <(thisboot) && from=stream=1
    want=$(timeout -k 10 60 ffprobe -v error -rtsp_transport tcp -select_streams v \
        -show_entries stream=width,height -of csv=s=x:p=0 "$URL/$from")
    curl -s -m 60 -u root:12345 -o "$WORK/snap.jpg" \
        "http://127.0.0.1:$HTTP/image.jpg" || return 1
    got=$(file "$WORK/snap.jpg" | grep -o 'JPEG image data.*' |
        grep -oE '[0-9]+x[0-9]+' | tail -1)
    [ -n "$got" ] && [ "$got" = "$want" ] ||
        { echo "    (/image.jpg: '${got:-not a JPEG}', $from '$want')"; return 1; }
}
# sadc MV: the photocell's level on SADC channel 0, in the kernel's mV
# (fh_sadc_v3: 1800 * raw / 4095, rounded the other way here)
sadc() {
    echo $((($1 * 4095 + 1799) / 1800)) > "$WORK/sadc.level"
    mon "qom-set /machine/sadc ch0 $(cat "$WORK/sadc.level")" >/dev/null
}
adc_near() {    # adc_near MV: night_adc_raw within 2% of it
    local v
    v=$(metric night_adc_raw)
    [ -n "$v" ] && [ $((v > $1 ? v - $1 : $1 - v)) -le $(($1 / 50 + 2)) ]
}
night_is() { [ "$(metric night_enabled)" = "$1" ]; }
# night_held 0|1 SECONDS: stays there.  A /metrics that does not answer is
# asked again, not taken for a change: under a loaded CI runner a read ran
# into curl's 10 s timeout, came back empty, and failed "dead band: night
# holds" while majestic had not left night.
night_held() {
    local v
    for _ in $(seq "$2"); do
        v=""
        for _ in 1 2 3; do
            v=$(metric night_enabled)
            [ -n "$v" ] && break
            sleep 1     # a refusal comes back at once: give it a moment
        done
        [ "$v" = "$1" ] ||
            { echo "    (night_enabled ${v:-unreadable}, want $1)"; return 1; }
        sleep 1
    done
}
# mic: /audio.pcm carries fh-xbus's 1 kHz tone, four seconds of it, whole.
# The stream is real time, so a fixed wall-clock window would also count
# majestic's start-up and what is still in flight when it closes (0.1-0.8 s
# under TCG on a busy host): read until four seconds have come, and call it
# stalled only when they have not within 15 s.  At 8 kHz the 1 kHz tone
# repeats every 8 samples, so a splice that is not a whole number of its
# cycles -- a torn or doubled chunk -- shows as a break in it.
mic() {
    python3 - "http://127.0.0.1:$HTTP/audio.pcm" "$WORK/mic.pcm" <<'PY'
import base64, signal, struct, sys, time, urllib.request
r, want, limit = 8000, 4 * 8000 * 2, 15


class Late(Exception):
    pass


def late(*_):
    raise Late()


req = urllib.request.Request(sys.argv[1], headers={
    'Authorization': 'Basic ' + base64.b64encode(b'root:12345').decode()})
d, t0 = b'', time.monotonic()
# the whole capture within the limit: the alarm ends a read still blocked
signal.signal(signal.SIGALRM, late)
signal.setitimer(signal.ITIMER_REAL, limit)
try:
    with urllib.request.urlopen(req, timeout=limit) as f:
        while len(d) < want:
            b = f.read1(want - len(d))
            if not b:
                break
            d += b
except (Late, OSError) as e:
    print('    (mic: %s)' % (e if not isinstance(e, Late) else 'deadline'))
finally:
    signal.setitimer(signal.ITIMER_REAL, 0)
took = time.monotonic() - t0
open(sys.argv[2], 'wb').write(d)
x = struct.unpack('<%dh' % (len(d) // 2), d[:len(d) // 2 * 2])
if len(x) < 4 * r or took > limit:
    print('    (mic: %.2f s of 4 in %.1f s, stalled)' % (len(x) / r, took))
    sys.exit(1)
s = x[r // 4:]              # the stream's first quarter second aside
w = r // 2
for o in range(0, len(s) - w + 1, w):
    v = s[o:o + w]
    z = sum(1 for i in range(1, w) if (v[i - 1] < 0) != (v[i] < 0))
    hz = z / 2 / (w / r)
    if max(abs(k) for k in v) < 200 or not 950 < hz < 1050:
        print('    (mic: %.0f Hz at %.2f s)' % (hz, (r // 4 + o) / r))
        sys.exit(1)
jumps = [i for i in range(len(s) - 8) if abs(s[i] - s[i + 8]) > 300]
if jumps:
    print('    (mic: %d breaks in the tone, the first at %.3f s)'
          % (len(jumps), (r // 4 + jumps[0]) / r))
    sys.exit(1)
print('    (mic: 4 s at 1 kHz, unbroken, in %.1f s)' % (time.monotonic() - t0))
PY
}
# amp 0|1: GPIO 4 (port 0 bit 4) an output and at that level; the monitor
# reads fh-gpio's DR and DDR through the device
amp() {
    local dr ddr
    dr=$(mon "xp /1wx 0xF0300000" | grep -oE ': 0x[0-9a-f]+' | tail -1 | cut -c3-)
    ddr=$(mon "xp /1wx 0xF0300004" | grep -oE ': 0x[0-9a-f]+' | tail -1 | cut -c3-)
    [ -n "$dr" ] && [ -n "$ddr" ] && [ $((ddr & 0x10)) != 0 ] &&
        [ $(((dr >> 4) & 1)) = "$1" ]
}
# speaker: a 2 s 440 Hz clip POSTed to /play_audio comes out of fh-xbus's
# output, all of it, with the amplifier up while it plays
speaker() {
    python3 -c 'import math, struct, sys
sys.stdout.buffer.write(b"".join(struct.pack("<h", int(6000 * math.sin(2 * math.pi * 440 * i / 8000))) for i in range(16000)))' \
        > "$WORK/tone.pcm"
    local from cpid
    from=$(stat -c %s "$WORK/speaker.wav")
    curl -sf -m 60 -u root:12345 -o /dev/null --data-binary @"$WORK/tone.pcm" \
        "http://127.0.0.1:$HTTP/play_audio" &
    cpid=$!
    pollfor 10 amp 1 || { echo '    (amp: never raised while playing)'; wait $cpid; return 1; }
    wait $cpid || return 1
    sleep 3
    python3 - "$WORK/speaker.wav" "$from" <<'PY'
import struct, sys
d = open(sys.argv[1], 'rb').read()
off = max(44, int(sys.argv[2]))
off -= (off - 44) % 2
x = struct.unpack('<%dh' % ((len(d) - off) // 2),
                  d[off:off + (len(d) - off) // 2 * 2])
r = 8000
idx = [i for i, v in enumerate(x) if abs(v) > 200]
if not idx:
    print('    (speaker: silent)')
    sys.exit(1)
a, b = idx[0], idx[-1]
s = x[a:b]
z = sum(1 for i in range(1, len(s)) if (s[i - 1] < 0) != (s[i] < 0))
hz = z / 2 / (len(s) / r)
print('    (speaker: %.2f s at %.0f Hz)' % ((b - a) / r, hz))
sys.exit(0 if (b - a) / r > 1.8 and 420 < hz < 460 else 1)
PY
}

# hd_sees: the ARC was handed a picture with something in it
hd_sees() {
    local v
    v=$(mon "qom-get /machine/xbus hd-luma" | tr -d '\r' | grep -oE '^[0-9]+' | tail -1)
    [ -n "$v" ] && [ "$v" -gt 0 ]
}
analytics() {
    curl -s -m 10 -u root:12345 "http://127.0.0.1:$HTTP/api/v1/analytics"
}
# person_at X Y W H: a human box from the object source at those fractions
# of the frame, within 2% of it
person_at() {
    analytics | python3 -c '
import json, sys
want = [float(v) for v in sys.argv[1:5]]
d = json.load(sys.stdin)
for s in d.get("sources", []):
    if s.get("src") != "object":
        continue
    for b in s.get("r", []):
        f = [b[0] / s["w"], b[1] / s["h"], b[2] / s["w"], b[3] / s["h"]]
        if b[4] == 1 and all(abs(a - w) < 0.02 for a, w in zip(f, want)):
            sys.exit(0)
print("    (analytics: %s)" % json.dumps(d)[:300])
sys.exit(1)' "$@"
}
# no_person: no object box is listed; a reply that does not parse (the
# guest too busy to answer in time) is asked again, and is never a person.
# 2 when none of three parses: nothing was seen, either way.
no_person() {
    local rc
    for _ in 1 2 3; do
        rc=0
        analytics | python3 -c '
import json, sys
try:
    d = json.load(sys.stdin)
except ValueError:
    sys.exit(2)
for s in d.get("sources", []):
    if s.get("src") == "object" and s.get("r"):
        sys.exit(1)' || rc=$?
        [ "$rc" = 2 ] || return "$rc"
        sleep 1
    done
    echo "    (no analytics reply that parses)"
    return 2
}
# door_still: an FH8856V200's false person on a door edge that never moved
# (OpenIPC/majestic#479) -- four boxes the detector stepped between, held a
# few seconds each, in a still part of the picture.  Under catchEverything a
# box that has not moved must score what balanced asks for, so at a score
# between the two presets' thresholds the door is listed only if the camera
# takes its steps for movement.
door_still() {
    local conf
    case ${FILE_ID:-$HD_MODEL} in
        86185770) conf=30 ;;    # body 2: catch 0.23, balanced 0.35
        73733930) conf=15 ;;    # body: 0.13 / 0.20
        *) conf=4 ;;            # head: 0.03 / 0.05
    esac
    curl -s -m 10 -u root:12345 "http://127.0.0.1:$HTTP/api/v1/set?objectDetect.sensitivity=catchEverything" >/dev/null
    sleep 3
    local seen=0 deaf=0 b rc
    for b in 94,361,78,347 113,511,63,278 94,361,78,347 113,511,63,278 88,378,88,394 109,444,78,347; do
        mon "qom-set /machine/xbus hd-boxes $b,$conf" >/dev/null
        for _ in 1 2 3; do
            sleep 1
            rc=0
            no_person || rc=$?
            case $rc in
                0) ;;
                2) deaf=$((deaf + 1)) ;;
                *) seen=$((seen + 1)); echo "    (listed at $(date +%T) under $b: $(analytics | head -c 300))" ;;
            esac
        done
    done
    mon "qom-set /machine/xbus hd-boxes \"\"" >/dev/null
    curl -s -m 10 -u root:12345 "http://127.0.0.1:$HTTP/api/v1/set?objectDetect.sensitivity=balanced" >/dev/null
    [ "$seen" = 0 ] || { echo "    (the door was listed in $seen of 18 polls)"; return 1; }
    [ "$deaf" = 0 ] || { echo "    ($deaf of 18 polls had no answer)"; return 1; }
}
# hd_mode_is N: the detector was made with model mode N (fh-xbus hd-mode)
hd_mode_is() {
    local m
    m=$(mon "qom-get /machine/xbus hd-mode" | tr -d '\r' | grep -oE '^[0-9]+' | tail -1)
    [ "$m" = "$1" ] || { echo "    (hd-mode is $m)"; return 1; }
}
detect_refused() {
    analytics | python3 -c '
import json, sys
d = json.load(sys.stdin)["detection"]
if "YS" not in d.get("reason", ""):
    print("    (detection: %s)" % d)
    sys.exit(1)'
}
detect_started() {
    analytics | python3 -c '
import json, sys
d = json.load(sys.stdin)["detection"]
if d.get("state") != "started" or "reason" in d:
    print("    (detection: %s)" % d)
    sys.exit(1)'
}

[ -z "$NIGHT_ADC" ] || sadc 1800
waitfor "login:" "$TIMEOUT" || { echo "FAIL: no login prompt"; tail -30 "$CON"; exit 1; }
# RTSP listens only once both encoders have a first frame, which takes
# longer with a sensor whose init list is long (I2C is slow here): checking
# a fixed time after the HTTP server came up found nothing on 554 yet.
waitfor "Cannot start SDK|RTSP server started" 180 || true
sleep 15
if grep -aq "Cannot start SDK" <(thisboot); then
    echo "  FAIL: majestic starts its SDK"
    thisboot | grep -a "majestic\[" | tail -15
    exit 1
fi
echo "  PASS: majestic starts its SDK"
check "stream=0 decodes" decodes stream=0
check "stream=1 decodes" decodes stream=1
check "/image.jpg is the size of the stream it is taken from" snapshot
if [ -n "$NIGHT_ADC" ]; then
    check "light: night_adc_raw ~1800" pollfor 20 adc_near 1800
    check "light: day" pollfor 10 night_is 0
    sadc 17
    check "covered: night_adc_raw ~17" pollfor 20 adc_near 17
    check "covered: night" pollfor 20 night_is 1
    sadc 800
    check "dead band: night_adc_raw ~800" pollfor 20 adc_near 800
    check "dead band: night holds" night_held 1 5
    sadc 1800
    check "light again: day" pollfor 20 night_is 0
    sadc 800
    check "dead band: day holds" night_held 0 5
fi
if [ "$AUDIO" = true ]; then
    check "mic: /audio.pcm carries the 1 kHz tone" mic
    check "speaker: amplifier down while silent" amp 0
    check "speaker: /play_audio comes out, amplifier up while it plays" speaker
    check "speaker: amplifier dropped after the hold" pollfor 10 amp 0
fi
if [ -n "$DETECT" ]; then
    case ${FILE_ID:-$HD_MODEL} in
        73733930) HD_NAME="body" ;;
        86185770) HD_NAME="body 2" ;;
        73733582) HD_NAME="head" ;;
        86185422) HD_NAME="head 2" ;;
        89724714|91952938|93787946) HD_NAME="YS" ;;
        *) HD_NAME="?" ;;
    esac
fi
if [ -n "$DETECT" ] && [ "$HD_NAME" = YS ]; then
    check "detect: a YS model is refused, and the log says why" \
        waitfor "one of the SDK's YS models" 60
    check "detect: detection reports the reason" pollfor 20 detect_refused
    check "detect: the ARC never made a detector for it" hd_mode_is 0
elif [ -n "$DETECT" ]; then
    check "detect: the ARC takes the model, the $HD_NAME model" \
        waitfor "ARC detect: the vendor's $HD_NAME model" 60
    check "detect: the ARC is handed the scaler's picture" pollfor 20 hd_sees
    check "detect: the model runs in mode 1" hd_mode_is 1
    mon "qom-set /machine/xbus hd-boxes 400,200,150,500,60" >/dev/null
    check "detect: a person reaches /api/v1/analytics where it is" \
        pollfor 30 person_at 0.400 0.200 0.150 0.500
    mon "qom-set /machine/xbus hd-boxes \"\"" >/dev/null
    check "detect: and goes when it leaves" pollfor 30 no_person
    check "detect: started, no fault" detect_started
    check "detect: a box that only steps between the window's sizes, with no motion under it, is no person" \
        door_still
fi
# after the streams: isp.ko never had to reset the ISP -- by a count it
# printed after the checks above, not one from before the last of them
isp_count() { tail -c +"$isp_from" "$CON" | tr -d '\r' | grep -a '^twin-isp-resets ' | tail -1 | awk '{print $2}'; }
isp_counted() { [ -n "$(isp_count)" ]; }
isp_steady() {
    local n
    isp_from=$(($(stat -c %s "$CON") + 1))
    pollfor 25 isp_counted || { echo '    (no ISP reset count on the console)'; return 1; }
    n=$(isp_count)
    [ "$n" = 0 ] || { echo "    (isp.ko reset the ISP $n times)"; return 1; }
}
check "the ISP never resets" isp_steady
reboots=$(cat "$WORK/reboots" 2>/dev/null || echo 0)
[ "$reboots" = 0 ] || echo "    (the guest rebooted $reboots time(s); bootargs now: $(uboot_bootargs | cut -d' ' -f1))"
no_loop() { [ "$reboots" -lt 3 ]; }
check "no reboot loop" no_loop
if [ $fail = 0 ]; then echo "PASS"; else echo "FAIL"; tail -40 "$CON"; fi
exit $fail
