#!/bin/bash
# The open FH8626V200 firmware (peterheinrich-zhaw/cleanFirmwarePoC; build
# it with qemu-boot/build-fh8626v200-open.sh) booted from its 8 MiB SPI NOR
# image on -M fh8626v200, and its camera run against the twin's scene
# (OpenIPC/firmware#3149).  Every stage has to print its milestone:
#
#   - the mask ROM stand-in loads the 2nd-stage loader ("ram", type 0x10)
#     into SRAM 0x10008000; the loader reads U-Boot over SPI0 from the
#     P25Q64H, selecting it with GPIO 6 the ROM left an output;
#   - U-Boot 2026.07 reads chip ID 0x20102801 and CNTFRQ 24 MHz; its
#     autoboot is stopped and "boot" typed, as its DW-timer delay assumes a
#     50 MHz clock the board's PMU is not known to give (the stock
#     kernels' tmr0_clk is 1 MHz), and a 2 s countdown would take 100;
#   - Linux 6.18 on the arch timer (PPI 11) and the GIC-400 finds the
#     SC2336 (chip ID 0xcb3a) and registers the camera, BusyBox comes up;
#   - cam-grab streams NV12: the driver's own AE and AWB, which measure the
#     frames the twin paints, settle at its target luma (110) and neutral
#     chroma with no frame dropped;
#   - the scene's light is tripled over QMP (qom-set /machine/scene
#     light): the next capture starts over-exposed and AE brings it back
#     down with a shorter exposure;
#   - MJPEG through the JPEG engine: the last frame is carried out over the
#     console in base64 and decoded (PIL, when installed) at 1920x1088.
#
# The shell is the firmware's /init on the console, no getty.  Result
# markers are built at run time ($((...))), as the console echoes the
# command line.
#
#   bash qemu-boot/test-fh8626v200-boot.sh --flash flash_image.bin \
#       [--qemu ./qemu-src/build/qemu-system-arm] [--timeout 600]
set -euo pipefail

FLASH=
QEMU=./qemu-src/build/qemu-system-arm
TIMEOUT=600
while [ $# -gt 0 ]; do
    case "$1" in
        --flash) FLASH=$2; shift 2 ;;
        --qemu) QEMU=$2; shift 2 ;;
        --timeout) TIMEOUT=$2; shift 2 ;;
        *) echo "unknown option $1" >&2; exit 2 ;;
    esac
done
if [ ! -f "$FLASH" ]; then
    echo "need --flash <flash_image.bin> (qemu-boot/build-fh8626v200-open.sh)" >&2
    exit 2
fi

WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT
cp "$FLASH" "$WORK/flash.bin"

python3 -I - "$QEMU" "$WORK" "$TIMEOUT" <<'EOF'
import base64
import io
import json
import os
import re
import socket
import subprocess
import sys
import time

qemu, work, timeout = sys.argv[1], sys.argv[2], int(sys.argv[3])
ser_path = os.path.join(work, 'serial.sock')
qmp_path = os.path.join(work, 'qmp.sock')
log = open(os.path.join(work, 'console.log'), 'wb')
proc = subprocess.Popen(
    [qemu, '-M', 'fh8626v200,flash-file=%s,flash-type=p25q64h' %
     os.path.join(work, 'flash.bin'),
     '-display', 'none', '-monitor', 'none', '-nic', 'none',
     '-serial', 'unix:%s,server=on,wait=on' % ser_path,
     '-qmp', 'unix:%s,server=on,wait=off' % qmp_path],
    stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
    stderr=open(os.path.join(work, 'qemu.err'), 'w'))
deadline = time.time() + timeout
failures = 0
buf = b''
pos = 0                         # how far wait() has consumed buf


def check(what, ok, shown=''):
    global failures
    failures += not ok
    print('  %s: %s%s' % ('PASS' if ok else 'FAIL', what,
                          ' (%s)' % shown if shown != '' else ''))
    sys.stdout.flush()


def connect(path):
    for _ in range(200):
        try:
            s = socket.socket(socket.AF_UNIX)
            s.connect(path)
            return s
        except OSError:
            time.sleep(0.05)
    raise SystemExit('cannot connect to ' + path)


ser = connect(ser_path)
ser.settimeout(0.2)


def wait(pattern, limit=120):
    """Read the console until pattern (bytes regex) matches what earlier
    waits have not consumed; consume up to the match."""
    global buf, pos
    end = min(time.time() + limit, deadline)
    while time.time() < end:
        m = re.search(pattern, buf[pos:])
        if m:
            pos += m.end()
            return m
        try:
            d = ser.recv(65536)
        except socket.timeout:
            continue
        if not d:
            break
        buf += d
        log.write(d)
        log.flush()
    return None


def run(cmd, limit=300):
    """A shell command; its output up to the run-time-built marker."""
    global pos
    n = pos = len(buf)
    ser.sendall(cmd.encode() + b'; echo END-$((6*7))\r')
    m = wait(rb'\nEND-42\r?\n', limit)
    return buf[n:].decode('latin1') if m else None


def qmp(cmd, **args):
    """One QMP command, within the test's deadline."""
    s = connect(qmp_path)
    s.settimeout(max(1.0, min(30.0, deadline - time.time())))
    r = {'error': 'no answer'}
    try:
        f = s.makefile('rw')
        f.readline()
        for c in ({'execute': 'qmp_capabilities'},
                  dict(execute=cmd, arguments=args)):
            f.write(json.dumps(c) + '\n')
            f.flush()
            while True:
                r = json.loads(f.readline())
                if 'return' in r or 'error' in r:
                    break
    except (OSError, ValueError) as e:
        r = {'error': str(e)}
    finally:
        s.close()
    return r


def samples(out):
    """cam-grab's once-a-second lines: (mean Y, Cb, Cr, exposure)."""
    return [(int(m[0]), int(m[1]), int(m[2]), int(m[3])) for m in
            re.findall(r'mean Y\s+(\d+), Cb\s+([-+]?\d+) Cr\s+([-+]?\d+), '
                       r'exposure\s+(\d+)', out or '')]


try:
    print('boot')
    check('mask ROM stand-in -> 2nd-stage loader',
          wait(rb'FH8626 SPI NOR -> DDR loader', 30) is not None)
    check('loader -> U-Boot over SPI0 (P25Q64H, GPIO 6 select)',
          wait(rb'U-Boot 2026', 30) is not None)
    m = wait(rb'CPU: +FH8626, chip id (0x[0-9a-f]+)\r?\n', 30)
    check('U-Boot reads the chip ID', m is not None and
          m.group(1) == b'0x20102801', m.group(1).decode() if m else '')
    m = wait(rb'CNTFRQ=(\d+) ', 30)
    check('generic timer at the 24 MHz crystal', m is not None and
          m.group(1) == b'24000000', m.group(1).decode() if m else '')
    check('autoboot offered', wait(rb'Hit any key', 60) is not None)
    ser.sendall(b'\r')
    wait(rb'=> ', 30)
    ser.sendall(b'boot\r')
    check('Linux 6.18', wait(rb'Linux version 6\.18', 60) is not None)
    m = wait(rb'SC2336 found, chip id (0x[0-9a-f]+)\r?\n', 120)
    check('the SC2336 on I2C 0', m is not None and m.group(1) == b'0xcb3a')
    check('BusyBox up', wait(rb'userspace is up', 120) is not None)
    wait(rb'# ', 30)
    out = run('grep -E "arch_timer|camera" /proc/interrupts')
    check('arch timer ticking on PPI 11', out is not None and
          re.search(r'[1-9]\d*\s+GIC-0\s+27 Level\s+arch_timer', out)
          is not None)

    print('camera: NV12, the driver\'s AE and AWB against the scene')
    out = run('cam-grab -f nv12 -n 150', 400)
    s = samples(out)
    last = s[-1] if s else None
    check('frames, none dropped', out is not None and
          re.search(r'frames: 150, .*\(0 dropped\)', out) is not None)
    check('AE settled at its target luma 110',
          last is not None and abs(last[0] - 110) <= 12,
          'mean Y %d' % last[0] if last else 'no samples')
    check('AWB neutral', last is not None and abs(last[1]) <= 20 and
          abs(last[2]) <= 20,
          'Cb %+d Cr %+d' % last[1:3] if last else 'no samples')

    print('camera: three times the light (QMP), AE follows')
    r = qmp('qom-set', path='/machine/scene', property='light', value=1800)
    check('qom-set /machine/scene light 1800', 'return' in r)
    out = run('cam-grab -f nv12 -n 150', 400)
    s2 = samples(out)
    both = bool(s2) and last is not None
    check('over-exposed at first', both and s2[0][0] > last[0] + 30,
          'mean Y %d' % s2[0][0] if s2 else 'no samples')
    check('and back at the target with a shorter exposure',
          both and abs(s2[-1][0] - 110) <= 12 and s2[-1][3] < last[3],
          'mean Y %d, exposure %d -> %d' % (s2[-1][0], last[3], s2[-1][3])
          if both else 'no samples')

    print('camera: MJPEG')
    out = run('cam-grab -f mjpeg -n 60 -o /tmp/f.jpg >/dev/null; '
              'echo B-$((1+1)); base64 /tmp/f.jpg; echo E-$((1+1))', 400)
    m = re.search(r'\nB-2\r?\n(.*?)\nE-2', out or '', re.S)
    jpg = base64.b64decode(''.join(m.group(1).split())) if m else b''
    check('a whole JPEG: SOI ... EOI', jpg[:2] + jpg[-2:] ==
          b'\xff\xd8\xff\xd9', '%d bytes' % len(jpg))
    try:
        from PIL import Image
    except ImportError:
        Image = None
        print('  SKIP: decoding (no PIL)')
    if Image:
        try:
            im = Image.open(io.BytesIO(jpg))
            g = im.convert('L').resize((96, 54))
            mean = sum(g.tobytes()) / (96 * 54)
            check('decodes at 1920x1088, the scene at the AE target',
                  im.size == (1920, 1088) and abs(mean - 110) <= 25,
                  '%dx%d, mean %.0f' % (im.size[0], im.size[1], mean))
        except Exception as e:
            check('decodes', False, e)
finally:
    proc.kill()
    proc.wait()

print('%s: %d failure(s)' % ('FAIL' if failures else 'PASS', failures))
if failures:
    # the console's last lines, the JPEG's base64 left out
    lines = [ln for ln in buf.decode('latin1').splitlines()
             if not re.fullmatch(r'[A-Za-z0-9+/=]{60,}\r?', ln)]
    print('console, last lines:')
    print('\n'.join(lines[-40:]))
sys.exit(1 if failures else 0)
EOF
