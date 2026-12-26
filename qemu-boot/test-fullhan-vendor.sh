#!/bin/bash
# Run a stock FH8626V100 camera's NOR dump (a Vatilon / Huishi IF26C53's)
# and check from outside that its firmware works:
#
#   bash qemu-boot/test-fullhan-vendor.sh --flash nor.bin [--soak SECONDS]
#
#   - one boot, still the same one at the end: its run.sh reboots the camera
#     when a module, the media system or the application fails;
#   - both RTSP streams decode without an error, at --fps or more, and the
#     main one's sound is the codec model's 1 kHz tone;
#   - the web page and a snapshot, which must be a JPEG that decodes;
#   - the application's motion alarm, and its person detector asking the ARC
#     about a picture that is not black (hd-detects, hd-luma);
#   - what the application plays reaches the WAV (its start-up prompt).
#
# Local only: a dump holds its camera's passwords and keys, so CI has none,
# and the run directory (the serial log too) is removed unless --keep.
# The dump is copied; nothing is typed at U-Boot or the login prompt. Needs
# ffmpeg, curl and python3. Frame rates need a host that is not busy.
set -u

QEMU=./qemu-src/build/qemu-system-arm
FLASH=
TYPE=by25q64as
SOAK=60
FPS=15
KEEP=0
PORT=19
while [ $# -gt 0 ]; do
    case "$1" in
        --qemu) QEMU=$2; shift 2 ;;
        --flash) FLASH=$2; shift 2 ;;
        --flash-type) TYPE=$2; shift 2 ;;
        --soak) SOAK=$2; shift 2 ;;          # seconds up, at least
        --fps) FPS=$2; shift 2 ;;
        --port) PORT=$2; shift 2 ;;          # host ports <port>554, <port>080
        --keep) KEEP=1; shift ;;
        *) echo "unknown option $1" >&2; exit 2 ;;
    esac
done
[ -f "$FLASH" ] || { echo "--flash: a NOR dump is needed" >&2; exit 2; }

WORK=$(mktemp -d "${TMPDIR:-/var/tmp}/fh-vendor.XXXXXX")
PID=
cleanup() {
    [ -n "$PID" ] && kill "$PID" 2>/dev/null && wait "$PID" 2>/dev/null
    if [ $KEEP -eq 1 ]; then echo "kept: $WORK"; else rm -rf "$WORK"; fi
}
trap cleanup EXIT
FAILED=0
check() {                                   # check NAME CONDITION...
    local name=$1; shift
    if "$@"; then echo "  PASS: $name"; else echo "  FAIL: $name"; FAILED=1; fi
}

# one monitor command, its answer
hmp() {
    python3 - "$WORK/mon" "$1" <<'PY'
import socket
import sys

s = socket.socket(socket.AF_UNIX)
s.connect(sys.argv[1])
s.settimeout(3)


def answer():
    b = b''
    while not b.endswith(b'(qemu) '):
        d = s.recv(65536)
        if not d:
            break
        b += d
    return b.decode(errors='replace').replace('\r', '')


answer()
s.sendall(sys.argv[2].encode() + b'\n')
print('\n'.join(answer().split('\n')[1:-1]))
PY
}
get() { hmp "qom-get /machine/vbus $1"; }

install -m 600 "$FLASH" "$WORK/nor.bin"
"$QEMU" -M "fh8626v100,flash-file=$WORK/nor.bin,flash-type=$TYPE" \
    -display none -monitor "unix:$WORK/mon,server,wait=off" \
    -serial "file:$WORK/serial.log" -d guest_errors -D "$WORK/qemu.log" \
    -global "fh-vbus.out-wav=$WORK/out.wav" \
    -nic "user,restrict=on,hostfwd=tcp:127.0.0.1:${PORT}554-:554,hostfwd=tcp:127.0.0.1:${PORT}080-:80" \
    </dev/null >"$WORK/err.log" 2>&1 &
PID=$!
START=$SECONDS

for _ in $(seq 90); do
    grep -aq "rtsp server started" "$WORK/serial.log" 2>/dev/null && break
    kill -0 $PID 2>/dev/null || break
    sleep 1
done
check "RTSP server up" grep -aq "rtsp server started" "$WORK/serial.log"
sleep 4

for p in main sub; do
    timeout 40 ffmpeg -v error -y -rtsp_transport tcp \
        -i "rtsp://127.0.0.1:${PORT}554/$p/av_stream" -t 8 -c copy \
        "$WORK/$p.mkv" </dev/null >"$WORK/$p.err" 2>&1 &
    PIDS="${PIDS:-} $!"
done
wait $PIDS
for p in main sub; do
    size=$(ffprobe -v error -select_streams v -show_entries \
           stream=codec_name,width,height -of csv=p=0 "$WORK/$p.mkv" 2>&1)
    n=$(ffprobe -v error -count_packets -select_streams v -show_entries \
        stream=nb_read_packets -of csv=p=0 "$WORK/$p.mkv" 2>/dev/null)
    ffmpeg -v error -i "$WORK/$p.mkv" -f null - </dev/null \
        >"$WORK/$p.dec" 2>&1
    check "$p stream: $size, ${n:-0} frames in 8 s" \
        [ "${n:-0}" -ge $((FPS * 8)) ]
    check "$p stream decodes without an error" \
        [ -s "$WORK/$p.mkv" -a ! -s "$WORK/$p.dec" ]
done
ffmpeg -v error -y -i "$WORK/main.mkv" -vn -ac 1 -f s16le "$WORK/main.pcm" \
    </dev/null 2>/dev/null
check "its sound is a 1 kHz tone" python3 - "$WORK/main.pcm" <<'PY'
import array
import sys

a = array.array('h', open(sys.argv[1], 'rb').read())
up = sum(1 for i in range(1, len(a)) if a[i - 1] < 0 <= a[i])
hz = up * 8000 / max(len(a), 1)
print('  %d samples, peak %d, %.0f Hz' % (len(a), max(a, default=0), hz))
sys.exit(not (len(a) > 8000 and max(a) > 1000 and 980 < hz < 1020))
PY

check "web page" curl -sf -m 10 -o "$WORK/index.html" \
    "http://127.0.0.1:${PORT}080/"
curl -s -m 10 -o "$WORK/snap.jpg" \
    "http://127.0.0.1:${PORT}080/cgi-bin/snapshot.cgi"
snap=$(ffprobe -v error -show_entries stream=codec_name,width,height \
       -of csv=p=0 "$WORK/snap.jpg" 2>&1 | head -1)
check "snapshot: $snap" [ "${snap%%,*}" = mjpeg ]

check "a box out of range is refused" \
    grep -q Error <<<"$(hmp 'qom-set /machine/vbus hd-boxes 1,2,3,4,900')"
check "boxes for the detector" [ -z \
    "$(hmp 'qom-set /machine/vbus hd-boxes 100,600,800,350,90')" ]
d0=$(get hd-detects); sleep 5; d1=$(get hd-detects); luma=$(get hd-luma)
check "the person detector is asked ($d0, 5 s later $d1)" \
    [ "${d1:-0}" -gt "${d0:-0}" ]
check "about a picture (mean luma $luma)" [ "${luma:-0}" -gt 16 ]
check "motion alarm" grep -aq "motion detect alarm start" "$WORK/serial.log"
check "the start-up prompt was played" [ \
    "$(stat -c %s "$WORK/out.wav" 2>/dev/null || echo 0)" -gt 1000 ]

left=$((SOAK - (SECONDS - START)))
[ $left -gt 0 ] && sleep $left
n0=$(get hd-detects); sleep 3; n1=$(get hd-detects)
check "up for $((SECONDS - START)) s in one boot" \
    [ "$(grep -ac 'Linux version' "$WORK/serial.log")" = 1 ]
check "and the application still at work ($n0, then $n1)" \
    [ "${n1:-0}" -gt "${n0:-0}" ]
timeout 20 ffmpeg -v error -y -rtsp_transport tcp \
    -i "rtsp://127.0.0.1:${PORT}554/main/av_stream" -t 3 -f null - \
    </dev/null >"$WORK/last.err" 2>&1
check "the main stream still decodes" [ $? = 0 -a ! -s "$WORK/last.err" ]
grep -E '^fh-' "$WORK/qemu.log" | sort | uniq -c | sed 's/^/  qemu: /'
[ $FAILED = 0 ] && echo PASS || echo FAILED
exit $FAILED
