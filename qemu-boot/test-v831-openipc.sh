#!/bin/bash
# OpenIPC on the V831 / V833 with Linux 7.3: U-Boot and the firmware of a
# v83x build, flashed as on a camera.  Milestones, in order: the SPL and
# U-Boot; the environment written from its prompt and read back; the kernel,
# its command line and its own flash split; EHCI, OHCI and the radio behind
# them; the SD card written and read back; the camera claimed on the console;
# Wi-Fi associated with a lease; a shell over SSH through it; the watchdog's
# reset, and a second boot that finds the first one's log in ramoops.
#
#   bash qemu-boot/test-v831-openipc.sh --uboot u-boot-v831-nor.bin \
#       --firmware firmware.bin [--machine v831] [--dtoverlay NAME] [--eth]
#       [--qemu ./qemu-src/build/qemu-system-arm] [--timeout 300] [--keep DIR]
#
# --eth checks the EMAC instead of the radio: with --dtoverlay v83x-emac on
# the V831.  Needs mkfs.vfat, and sshpass and ssh for the SSH steps.
set -euo pipefail

UBOOT= FIRMWARE= MACHINE=v831 OVERLAY= ETH=0 TIMEOUT=300 KEEP=
QEMU=./qemu-src/build/qemu-system-arm
while [ $# -gt 0 ]; do
    case "$1" in
        --uboot) UBOOT=$2; shift 2 ;;
        --firmware) FIRMWARE=$2; shift 2 ;;
        --machine) MACHINE=$2; shift 2 ;;
        --dtoverlay) OVERLAY=$2; shift 2 ;;
        --eth) ETH=1; shift ;;
        --qemu) QEMU=$2; shift 2 ;;
        --timeout) TIMEOUT=$2; shift 2 ;;
        --keep) KEEP=$2; shift 2 ;;
        *) echo "unknown option $1" >&2; exit 2 ;;
    esac
done
if [ ! -f "$UBOOT" ] || [ ! -f "$FIRMWARE" ]; then
    echo "need --uboot <u-boot-v83x-nor.bin> and --firmware <firmware.bin>" >&2
    exit 2
fi

WORK=$(mktemp -d)
cleanup() {
    [ -z "$KEEP" ] || { mkdir -p "$KEEP"; cp "$WORK"/*.log "$KEEP"/; }
    rm -rf "$WORK"
}
trap cleanup EXIT

python3 -I - "$UBOOT" "$FIRMWARE" "$WORK" <<'PY'
import struct, sys
boot, fw = (open(f, 'rb').read() for f in sys.argv[1:3])
size = 8 << 20 if 0x50000 + len(fw) <= 0x7b0000 else 16 << 20
assert len(boot) <= 0x40000 and 0x50000 + len(fw) <= size
img = bytearray(b'\xff' * size)
img[:len(boot)] = boot
img[0x50000:0x50000 + len(fw)] = fw
open(sys.argv[3] + '/flash.bin', 'wb').write(img)
mbr = bytearray(1 << 20)
mbr[446:462] = struct.pack('<B3sB3sII', 0, b'\0\0\0', 0x0c, b'\0\0\0',
                           2048, 127 * 2048)
mbr[510:512] = b'\x55\xaa'
open(sys.argv[3] + '/sd.img', 'wb').write(mbr)
PY
truncate -s 127M "$WORK/p1"
mkfs.vfat -F 32 "$WORK/p1" >/dev/null
cat "$WORK/p1" >> "$WORK/sd.img"
rm "$WORK/p1"

python3 -I - "$QEMU" "$MACHINE" "$WORK" "$TIMEOUT" "$OVERLAY" "$ETH" <<'PY'
import os, re, socket, subprocess, sys, time

qemu, machine, work, limit, overlay, eth = sys.argv[1:]
eth = eth == '1'
t0, end = time.time(), time.time() + float(limit)
probe = socket.socket()
probe.bind(('127.0.0.1', 0))
port = probe.getsockname()[1]
probe.close()
net = 'user,id=n,hostfwd=tcp:127.0.0.1:%d-:22' % port
nic = (['-nic', net.replace(',id=n', '')] if eth else
       ['-nic', 'none', '-netdev', net, '-device',
        'atbm-wifi,bus=usb-bus.0,netdev=n,ssid=OpenIPC,psk=12345678'])
jedec = 0xc84017 + (os.path.getsize(work + '/flash.bin') > 8 << 20)
q = subprocess.Popen(
    [qemu, '-M', '%s,sensor=sp2305,flash-file=%s/flash.bin,flash-jedec=%d'
     % (machine, work, jedec),
     '-display', 'none', '-monitor', 'none',
     '-serial', 'unix:%s/ser.sock,server=on,wait=on' % work,
     '-drive', 'if=sd,index=0,format=raw,file=%s/sd.img' % work] + nic,
    stderr=open(work + '/qemu.log', 'w'))
log = open(work + '/console.log', 'wb')
buf, at = b'', 0


def fail(what):
    print('FAIL', what)
    print(buf[-3000:].decode('latin1'))
    q.kill()
    sys.exit(1)


def wait(pat, what, secs=90, quiet=False):
    global buf, at
    stop = min(end, time.time() + secs)
    while True:
        m = re.search(pat, buf[at:])
        if m:
            at += m.end()
            if not quiet:
                print('ok   %-52s %6.1fs' % (what, time.time() - t0),
                      flush=True)
            return m
        if time.time() > stop or q.poll() is not None:
            fail('waiting for: ' + what)
        try:
            d = s.recv(65536)
            log.write(d)
            log.flush()
            buf += d
        except socket.timeout:
            pass


def sh(cmd, pat, what, secs=60):
    """Run cmd; the end marker is computed, so its echo does not match."""
    s.sendall(cmd.encode() + b'; echo E$((40+2))D\r')
    m = wait(rb'(?s)(.*?)E42D', what, secs, quiet=True)
    out = m[1].replace(b'\r', b'').split(b'\n', 1)[-1]
    if not re.search(pat, out):
        fail('%s: %r' % (what, out[-600:]))
    print('ok   %-52s %6.1fs' % (what, time.time() - t0), flush=True)
    return out


def uboot(cmd):
    s.sendall(cmd.encode() + b'\r')
    wait(rb'OpenIPC # ', cmd, 20, quiet=True)


for _ in range(100):
    if os.path.exists(work + '/ser.sock'):
        break
    time.sleep(0.1)
s = socket.socket(socket.AF_UNIX)
s.connect(work + '/ser.sock')
s.settimeout(0.3)

wait(rb'U-Boot SPL', 'the SPL runs')
wait(rb'U-Boot 20\d\d', 'U-Boot runs')
wait(rb'Hit Ctrl-C', 'autoboot counts', quiet=True)
s.sendall(b'\x03')
wait(rb'OpenIPC # ', 'autoboot stopped')
if not eth:
    for v in ['wlandev atbm603x-generic-usb', 'wlanssid OpenIPC',
              'wlanpass 12345678', 'wlanmac 02:00:00:83:10:01']:
        uboot('setenv ' + v)
uboot('setenv serial# 0283183183183183')
if overlay:
    uboot('setenv dtoverlay ' + overlay)
uboot('saveenv')
s.sendall(b'reset\r')
wait(rb'Starting kernel', 'the environment is saved, the kernel loaded')
wait(rb'Linux version 7\.\d+', 'Linux runs')
if overlay:
    wait(rb'dtoverlay: applied ' + overlay.encode(), 'dtoverlay= applied')
wait(rb'login: ', 'the login prompt')
time.sleep(1)
s.sendall(b'root\r')
m = wait(rb'[Nn]ew password:|[Pp]assword:|# ', 'a claim or a shell', 30)
if b'password' in m[0].lower():
    s.sendall(b'qemu-bench-83\r')
    wait(rb'(?i)(retype|again|repeat|confirm)[^\n]*:', 'password again', 20, True)
    s.sendall(b'qemu-bench-83\r')
    wait(rb'# $', 'the camera is claimed on the console', 30)

W = ('W=$(sed "s/.*bootcount=//; s/ .*//" /proc/cmdline); ')
out = sh(W + 'devmem $W', rb'(?i)0xb001000[12]',
         'U-Boot counted this boot')
print('     boot counter', out.split()[-1].decode())
sh('cat /sys/bus/usb/devices/usb[12]/product | sort',
   rb'EHCI Host Controller\n[^\n]*OHCI controller',
   'EHCI and OHCI are registered')
sh('cat /proc/mtd', rb'"kernel"[\s\S]*"rootfs"[\s\S]*"rootfs_data"',
   'the kernel split the flash')
sh('mount | grep overlay', rb'/overlay type jffs2 \(rw',
   'the overlay is writable')
sh('cat /proc/cmdline; grep Serial /proc/cpuinfo',
   rb'bootcount=0x[\s\S]*ramoops.mem_address=0x[\s\S]*: 0283183183183183',
   'U-Boot\'s command line and serial number')
sh('M=$(mount | grep -m1 mmcblk0p1 | cut -d" " -f3); [ -n "$M" ] || '
   '{ M=/mnt/sd; mkdir -p $M; mount /dev/mmcblk0p1 $M; }; '
   'head -c 8000000 /dev/urandom > $M/t; sync; A=$(md5sum < $M/t); umount $M; '
   'mount /dev/mmcblk0p1 $M; B=$(md5sum < $M/t); rm $M/t; '
   '[ "$A" = "$B" ] && echo same-$((6*7))', rb'same-42',
   'the SD card keeps 8 MB over a remount', 120)
sh('lsmod | grep -cE "^(vin_v4l2|sp2305_mipi|cedar_ve|sun8i_v831_codec) "; '
   'i=0; while [ ! -e /dev/video0 ] && [ $i -lt 10 ]; do i=$((i+1)); sleep 1; '
   'done; for f in video0 cedar_dev snd/pcmC0D0c; do [ -c /dev/$f ] && '
   'echo have-$f; done', rb'(?m)^4\nhave-video0\nhave-cedar_dev\nhave-snd',
   'camera, video engine and sound drivers together')
dev = 'eth0' if eth else 'wlan0'
if not eth:
    sh('i=0; while [ $i -lt 30 ]; do i=$((i+1)); '
       'wpa_cli -i wlan0 status | grep -q =COMPLETED && break; sleep 1; done; '
       'wpa_cli -i wlan0 status', rb'wpa_state=COMPLETED', 'Wi-Fi associates')
sh('i=0; while [ $i -lt 30 ]; do i=$((i+1)); '
   'ip -4 a show %s | grep -q inet && break; sleep 1; done; ip -4 a show %s'
   % (dev, dev), rb'inet 10\.0\.2\.', 'a DHCP lease on ' + dev)


def ssh(cmd, what):
    for _ in range(10):
        r = subprocess.run(
            ['sshpass', '-p', 'qemu-bench-83', 'ssh', '-n',
             '-o', 'StrictHostKeyChecking=no',
             '-o', 'UserKnownHostsFile=/dev/null', '-o', 'LogLevel=ERROR',
             '-o', 'ConnectTimeout=8', '-p', str(port), 'root@127.0.0.1', cmd],
            capture_output=True, text=True)
        if r.returncode == 0:
            print('ok   %-52s %6.1fs' % (what, time.time() - t0), flush=True)
            return r.stdout
        time.sleep(3)
    fail('%s: %s' % (what, r.stderr))


print(ssh('uname -a; free | head -2; grep -i serial /proc/cpuinfo',
          'a shell over SSH').rstrip())
sh('dmesg | grep -cE "Oops|BUG:|WARNING:|Call trace|refcount|[Pp]age fault for"', rb'(?m)^0$',
   'no oops or warning in the log')
out = sh(W + 'i=0; while [ $i -lt 40 ]; do i=$((i+1)); '
         '[ "$(devmem $W)" = 0x00000000 ] && break; sleep 1; done; devmem $W',
         rb'0x00000000', 'S99bootok cleared the boot counter')
print('     boot counter', out.split()[-1].decode())
s.sendall(b'echo "<2>mark-$((6*7))" > /dev/kmsg; sync; echo 1 > /proc/sys/kernel/panic; '
          b'echo 1 > /proc/sys/kernel/sysrq; echo c > /proc/sysrq-trigger\r')
wait(rb'U-Boot SPL', 'a panic resets through the watchdog', 60)
wait(rb'login: ', 'the second boot')
time.sleep(1)
s.sendall(b'root\r')
wait(rb'assword:', 'password', 20, True)
s.sendall(b'qemu-bench-83\r')
wait(rb'# $', 'shell', 20, True)
sh('grep -ac mark-$((6*7)) /sys/fs/pstore/console-*; '
   'gzip -dc /etc/crash/crash.tar.gz | tar xOf - | grep -aE "mark-42|Kernel panic"',
   rb'(?m)^[1-9][0-9]*$[\s\S]*mark-42[\s\S]*Kernel panic',
   'ramoops kept the log, S98crashlog the crash')
q.terminate()
PY
