#!/bin/bash
# Majestic on the Anyka twins, from the nightly as released.
#
#   --soc ev200  OpenIPC/firmware's openipc.ak3918ev200-nor-lite.tgz on the
#                ak3918ev200 machine (SC1345, the 8290 encoder: ak-cam and
#                ak-venc), with the firmware release's U-Boot
#   --soc ev300  OpenIPC/builder's ak3918ev300_lite_heimvision-pe3020w
#                (the HeimVision PE3020-W of OpenIPC/builder#234: JX-F37,
#                ak_camera, the Allegro core through uio_vcodec and the
#                SDK's encoder library) on the ak3918ev300 machine
#   --soc ev330  OpenIPC/firmware's openipc.ak3918ev330-nor-lite-split.tgz on
#                the ak3918ev330 machine (JX-F37 on the EV330's ISP, the
#                Allegro core with the EV330's ID3 and L2), with majestic,
#                its json-c, init script and the JX-F37 tuning taken from the
#                ev300 image (the generic EV330 image has none of them) and
#                the firmware release's U-Boot. The kernel has to drive the
#                EV330's ISP table and give the encoder its ION carve-out
#                (OpenIPC/linux#932); until the nightly's does, pass one
#                built from that branch with --kernel
#
# The image is the release's: its U-Boot, kernel and squashfs, written to
# an 8 MiB NOR at OpenIPC's offsets (U-Boot at 0, the kernel at 0x50000, the
# root at 0x250000) with rootfs_data erased, so U-Boot boots it with its own
# environment as on a camera. Four changes to the root, and only these:
# root's password is 12345 (an unclaimed camera streams nothing, and is
# claimed here as the Ingenic twin's test claims it), majestic.yaml turns
# the second stream on at its automatic size and logs at debug level, S31codec sets the
# main stream's codec (--codec) after the first-boot customizer, which
# sets its own (the PE3020-W's: H.264), and rc.local mirrors
# the syslog, where majestic logs, to the console the checks read.
#
# What is checked:
#   - majestic reaches the first frame ("anyka: first frame") and never
#     logs "Cannot start SDK" or a stuck encoder ("no encoder interrupt");
#   - the settings schema offers the codecs the encoder has, and no other;
#   - the second stream, left at its automatic size, is the largest of the
#     frame's shape the sub channel takes: 640x360 on the EV200, whose sub
#     scaler is 640 wide (OpenIPC/majestic#424), 800x448 on the EV300;
#   - the main stream is in the codec asked for, by ffprobe (H.264 on the
#     EV200 whatever is asked: its 8290 has no HEVC);
#   - 50 pictures of each RTSP stream decode, by ffmpeg's own count, with
#     ffmpeg saying nothing at error level (bar the RTP timestamps);
#   - /image.jpg is a JPEG of the main stream's size;
#   - EV300 and EV330 (OpenIPC/majestic#521): in a scene that scrolls 28
#     rows a frame, played by the ISP for the check, every I picture and the
#     last P picture before it that shows the same frame agree in every
#     macroblock -- a majestic that gives the EV330's encoder more L2 window
#     than its 0x28000 bytes codes coloured blocks into the P pictures;
#   - automatic day and night from the ISP's own exposure state, with no
#     light sensor (OpenIPC/majestic#420): /metrics carries isp_again, the
#     camera is in day under the default light, goes to night when the
#     scene goes dark (qom-set /machine/isp light 1, the lens covered), and
#     back to day when it is lit again;
#   - no battery is reported until one is set; on EV300, whose SAR ADC the
#     model has, battery.* on AIN0 reads the voltage set with qom-set
#     /machine/sysctrl ain0 as charge and charging (OpenIPC/majestic#421);
#   - audio (OpenIPC/majestic#418): on EV200 the twin's codec feeds the ADC a
#     1 kHz sine, which RTSP must carry, and /play_audio's 440 Hz must reach
#     the DAC (-global ak-adda.dac-sink); the PE3020-W disables its codec,
#     so there audio is refused and video goes on; on AV100 majestic opens
#     both at the camera's 48 kHz, /audio.pcm carries the 1 kHz and the 440
#     Hz reaches the DAC, and a majestic stopped with them open ends, so
#     S95majestic stop and start give a new one;
#   - AV100: day and night as above, through the guest, and the vendor AE's
#     AvgLumi (/proc/umap/isp0) following the light;
#   - AV100, the oQo ICF001's Wi-Fi (OpenIPC/majestic#525): its RTL8733BU
#     (rtl8733bu-wifi) behind the GPIO 98 rail (usb-power-gpio=98) on the
#     USB host, an access point with WPA2-PSK behind it.  As on the camera:
#     the first boot's customizer sets wlandev, S40network raises the rail
#     and loads 8733bu, which enumerates the dongle; wlanssid / wlanpass are
#     set with fw_setenv and wlan0 joins and takes a DHCP lease.  The
#     stream checks wait for S97qrscan's minute of QR scanning after boot
#     (wlandev starts it) to end, with no OOM; after the power cycle with
#     the sub stream saved wlan0 joins again at boot, and the memory left
#     once that minute is over is reported (MemAvailable; the camera read
#     ~3.5 MB, measured another way: docs/anyka.md);
#   - an infrared night is grey: /night/on takes /image.jpg's saturation to
#     0 (the tuning's night style), /night/off brings it back, and both
#     streams survive the switches (OpenIPC/majestic#423), and image.mirror
#     survives them, though a style reloads the ISP's orientation;
#   - EV200 (OpenIPC/majestic#425): audio.volume sets the codec's analog
#     microphone gain live, and a software boost above 50; the ADC's DC
#     offset is there in /audio.pcm until
#     audio.vqe's high-pass takes it out, and its AGC lifts a quiet mic;
#   - OpenIPC/majestic#438: /api/v1/pinmux has the EV200's 79 pads;
#   - #442: image.saturation and luminance are live on the ISP's YUV effect;
#   - #443: isp.exposure / aGain / ispGain cap the AE and give it back when
#     cleared; isp.awbMode manual with a red gain turns the picture red;
#   - #444, on an EV200 kernel with ak-venc's V4L2_CID_ROTATE: image.rotate
#     90 stands both streams and the snapshot on end, and turns them back;
#   - isp.hdr: hlg puts the HLG curve in the ISP and labels the main stream
#     BT.709 / ARIB STD-B67, where SDR carried no such label
#     (OpenIPC/majestic#419);
#   - EV200, the IR-cut filter (OpenIPC/majestic#468): the kernel leaves its
#     pads to majestic, and night mode moves the twin's filter (ak-isp.c).
#     By default it is the machine's, one pad, 42, held high for night (the
#     A03AK2H1N_JW_SC1345's): irCutPin1 42 alone, the filter out at night
#     and still out a while after, in by day.  With --ircut-gpios 42:41 it
#     is a coil bridge: irCutPin1/2 42 / 41, and the pin search's pair
#     pulse swings it and turns the picture the magenta the WebUI's search
#     looks for.  An EV200 kernel whose device tree still hands the pads to
#     its user-gpio driver fails the first check.
#
#   test-anyka-majestic.sh --soc ev200|ev300|ev330|av100 [--firmware TGZ] [--uboot BIN]
#                          [--kernel UIMAGE] [--majestic BIN] [--work DIR]
#                          [--qemu Q] [--timeout SECONDS] [--keep]
#                          [--codec h264|h265] [--sensor NAME]
#                          [--sensor-reset N|none] [--ircut-gpios PAD|OUT:IN]
#   --firmware  a local package in place of the nightly (the .tgz with the
#               uImage and rootfs.squashfs); --kernel and --majestic replace
#               the one file in it, to try a fix before it is released
#   --sensor    another catalogue sensor in place of the machine's own
#               (sensor=, e.g. gc1054 or sc2335 on EV200), to check that
#               its driver and tuning bring up the stream
#   --sensor-reset  the GPIO the sensor's reset is wired to (sensor-reset=),
#               for a kernel whose device tree is another board's: the
#               generic ak3918ev300_lite kernel boots the EVB's tree, reset
#               49, where the machine models the PE3020-W's 79, and without
#               it the sensor answers its ID but sends no frame
#   --ircut-gpios  the IR-cut filter's wiring (ircut-gpios=): one pad held
#               high for night (EV200's default, 42), or a coil bridge's
#               OUT:IN sides (42:41, OpenIPC's EV200 device tree)
#   --codec     the main stream's codec, h264 or h265 (h264 by default,
#               h265 on AV100; the EV200's 8290 has no HEVC). AV100's
#               default is the oQo ICF001's as it ships: majestic picks
#               HEVC there and the image's customizer sets none. It matters
#               for the vendor heap: at 2560x1440 an H.264 main stream
#               takes 12.6 MB and a 2.16 MB stream buffer, HEVC 12.1 MB and
#               1.72 MB, and only the second leaves the JPEG encoder room
#               (OpenIPC/majestic#511). So a default av100 run covers HEVC;
#               --codec h264 runs the H.264 case, where /image.jpg fails
#   --timeout   seconds for the boot to reach the first frame, login prompt
#               included (one deadline, so a hung boot still leaves the step
#               time to print the console)
# The EV200 nightly comes through fetch-openipc-lite.sh, which takes the
# newer of the plain and the split release, so a chip that moves to the split
# one is not tested on its frozen plain archive.
# Needs ffmpeg, ffprobe, curl, jq, unsquashfs, mksquashfs, openssl and file on
# PATH.
set -eu

HERE=$(cd "$(dirname "$0")" && pwd)
QEMU=$HERE/../qemu-src/build/qemu-system-arm
SOC=
FW=
UBOOT=
KERNEL=
BIN=
WORK=
TIMEOUT=600
KEEP=
CODEC=
SENSOR=
SENSOR_RESET=
IRCUT=

while [ $# -gt 0 ]; do
    case $1 in
    --soc) SOC=$2; shift ;;
    --firmware) FW=$2; shift ;;
    --uboot) UBOOT=$2; shift ;;
    --kernel) KERNEL=$2; shift ;;
    --majestic) BIN=$2; shift ;;
    --work) WORK=$2; shift ;;
    --qemu) QEMU=$2; shift ;;
    --timeout) TIMEOUT=$2; shift ;;
    --keep) KEEP=1 ;;
    --codec) CODEC=$2; shift ;;
    --sensor) SENSOR=$2; shift ;;
    --sensor-reset)
        # it goes into -M's comma list: a GPIO 0..95 or none, nothing else
        case $2 in
        none|[0-9]|[1-8][0-9]|9[0-5]) SENSOR_RESET=$2 ;;
        *) echo "--sensor-reset: a GPIO number 0..95, or none" >&2; exit 2 ;;
        esac
        shift ;;
    --ircut-gpios)
        # it goes into -M's comma list and into JSON numbers: PAD or
        # OUT:IN, each GPIO 0..95 in plain decimal (no leading zero, which
        # JSON refuses), the two different; checked here, before the image
        # is built, rather than by QEMU after it
        ok=1
        case $2 in
        *[!0-9:]*|:*|*:|*:*:*|'') ok= ;;
        esac
        if [ -n "$ok" ]; then
            for g in $(echo "$2" | tr ':' ' '); do
                case $g in
                [0-9]|[1-8][0-9]|9[0-5]) ;;
                *) ok= ;;
                esac
            done
            case $2 in *:*) [ "${2%%:*}" != "${2#*:}" ] || ok= ;; esac
        fi
        [ -n "$ok" ] || { echo "--ircut-gpios: PAD or OUT:IN, GPIOs 0..95, two different" >&2; exit 2; }
        IRCUT=$2
        shift ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
    esac
    shift
done
case $SOC in
ev200) CHIP=ak3918ev200; REPO=OpenIPC/firmware
       ASSET=openipc.ak3918ev200-nor-lite.tgz ;;
ev300) CHIP=ak3918ev300; REPO=OpenIPC/builder
       ASSET=ak3918ev300_lite_heimvision-pe3020w-nor-split.tgz ;;
av100) CHIP=ak3918av100; REPO=OpenIPC/builder
       ASSET=ak3918av100_lite_oqo-icf001-nor-split.tgz
       # the oQo ICF001 as released: its MIS5001, which answers MIS4001's
       # ID, with its reset on GPIO 23 (ak3918av100-oqo-icf001.dts). The
       # board has no Ethernet (its tree disables the MAC; the camera is on
       # a USB Wi-Fi dongle), so the checks reach majestic from inside the
       # guest, through a shell on UART 2 (gsh below), not over the network.
       SENSORS=${SENSORS:-mis4001@0x30:23}
       # its radio: an RTL8733BU on the USB host, its 3.3 V on GPIO 98
       # (/etc/wireless/usb's rtl8733bu-oqo-icf001 raises it), joined to
       # the model's WPA2-PSK access point
       WIFI_PSK=openipc-twin
       WIFI_ARGS="-netdev user,id=wl -device rtl8733bu-wifi,netdev=wl,port=1,ssid=OpenIPC,psk=$WIFI_PSK"
       USB_POWER=98
       NONET=1 ;;
ev330) CHIP=ak3918ev330; REPO=OpenIPC/firmware
       ASSET=openipc.ak3918ev330-nor-lite-split.tgz
       # OpenIPC's generic EV330 image has no majestic and no sensor
       # tuning; the EV300 board image (ev300 above) has both, built for
       # the same toolchain and ISP: majestic (replaced by --majestic), its
       # json-c, its init script and the EULA it ships with, and the
       # JX-F37's tuning are taken from there (and the overlay's font from
       # OpenIPC/firmware's majestic-fonts) -- what the reporter of
       # OpenIPC/majestic#521 ran, the EV300 build of majestic on an EV330
       MJ_REPO=OpenIPC/builder
       MJ_ASSET=ak3918ev300_lite_heimvision-pe3020w-nor-split.tgz
       MJ_CHIP=ak3918ev300 ;;
*) echo "--soc ev200, ev300, ev330 or av100" >&2; exit 2 ;;
esac
if [ -z "$CODEC" ]; then
    case $SOC in av100) CODEC=h265 ;; *) CODEC=h264 ;; esac
fi
case $CODEC in
h264) PROBED=h264 ;;
h265) PROBED=hevc ;;
*) echo "--codec h264 or h265" >&2; exit 2 ;;
esac
# The codecs the encoder has, which is what the settings schema must offer:
# the EV200's 8290 has no HEVC, the EV300's Allegro core has both
# (OpenIPC/majestic#417). Asked for H.265 on the EV200, majestic puts the
# saved value back to its default and streams H.264.
# The second stream's automatic size: the EV200's sub channel is 640 wide, so
# its 16:9 frame is 640x360 there (OpenIPC/majestic#424), and the AV100's is
# capped there too, or the JPEG encoder does not fit beside it
# (OpenIPC/majestic#525); elsewhere 800x448
case $SOC in
ev200|av100) SUB_AUTO=640x360 ;;
*) SUB_AUTO=800x448 ;;
esac
case $SOC in
ev200) OFFERED=h264
       if [ "$CODEC" = h265 ]; then PROBED=h264; fi ;;
ev300|ev330|av100) OFFERED="h264 h265" ;;
esac
for t in ffmpeg ffprobe curl jq unsquashfs mksquashfs openssl file; do
    command -v $t >/dev/null || { echo "$t is not on PATH" >&2; exit 2; }
done

WORK=${WORK:-$(mktemp -d)}
mkdir -p "$WORK"
WORK=$(cd "$WORK" && pwd)
fetch() {       # fetch REPO ASSET OUT
    curl -sfL --retry 3 -o "$3" \
        "https://github.com/$1/releases/download/latest/$2"
}
if [ -z "$UBOOT" ]; then
    UBOOT=$WORK/u-boot-$CHIP-nor.bin
    fetch OpenIPC/firmware "u-boot-$CHIP-nor.bin" "$UBOOT" ||
        { echo "no u-boot-$CHIP-nor.bin on OpenIPC/firmware" >&2; exit 1; }
fi
rm -rf "$WORK/pkg"
mkdir -p "$WORK/pkg"
if [ -n "$FW" ]; then
    NAME=$(basename "$FW")
    tar xzf "$FW" -C "$WORK/pkg"
elif [ "$SOC" = ev200 ]; then
    NAME="$REPO's latest $CHIP lite NOR release"
    bash "$HERE/fetch-openipc-lite.sh" "$CHIP" "$WORK/pkg" >/dev/null ||
        { echo "no $NAME" >&2; exit 1; }
else
    NAME=$ASSET
    FW=$WORK/$ASSET
    fetch "$REPO" "$ASSET" "$FW" ||
        { echo "no $ASSET on $REPO's latest release" >&2; exit 1; }
    tar xzf "$FW" -C "$WORK/pkg"
fi
# builder's split package is one firmware.bin: the uImage, then the root.
# OpenIPC/builder publishes only the split layout now (its fixed-layout
# packages stopped at 2026-12-19, with a majestic that has no Anyka overlay),
# so both the image and the EV330's majestic come from one.
unsplit() {     # unsplit DIR CHIP: firmware.bin into uImage / rootfs.squashfs
    python3 - "$1/firmware.bin.$2" "$1/uImage.$2" "$1/rootfs.squashfs.$2" <<'PY'
import struct, sys
src, kout, rout = sys.argv[1:]
d = open(src, 'rb').read()
assert d[:4] == b'\x27\x05\x19\x56', 'no uImage at the start'
klen = 64 + struct.unpack('>I', d[12:16])[0]
root = d.find(b'hsqs', klen)
assert root > 0, 'no squashfs after the uImage'
open(kout, 'wb').write(d[:klen])
open(rout, 'wb').write(d[root:])
print(hex(root))
PY
}
if [ -f "$WORK/pkg/firmware.bin.$CHIP" ] && [ ! -f "$WORK/pkg/uImage.$CHIP" ]; then
    # the split layout: firmware.bin goes to flash 0x50000 as it is, and
    # the kernel takes the root from where it follows the uImage
    SPLIT_ROOT=$(unsplit "$WORK/pkg" "$CHIP") ||
        { echo "$NAME: cannot split firmware.bin.$CHIP" >&2; exit 1; }
fi
KERNEL=${KERNEL:-$WORK/pkg/uImage.$CHIP}
ROOT=$WORK/pkg/rootfs.squashfs.$CHIP
[ -f "$KERNEL" ] && [ -f "$ROOT" ] ||
    { echo "$NAME has no uImage.$CHIP / rootfs.squashfs.$CHIP" >&2; exit 1; }

RFS=$WORK/rfs
rm -rf "$RFS"
unsquashfs -q -d "$RFS" "$ROOT" >/dev/null
if [ -n "${MJ_ASSET:-}" ]; then
    fetch "$MJ_REPO" "$MJ_ASSET" "$WORK/$MJ_ASSET" ||
        { echo "no $MJ_ASSET on $MJ_REPO's latest release" >&2; exit 1; }
    rm -rf "$WORK/mjpkg" "$WORK/mjrfs"
    mkdir -p "$WORK/mjpkg"
    tar xzf "$WORK/$MJ_ASSET" -C "$WORK/mjpkg"
    if [ ! -f "$WORK/mjpkg/rootfs.squashfs.$MJ_CHIP" ]; then
        unsplit "$WORK/mjpkg" "$MJ_CHIP" >/dev/null ||
            { echo "$MJ_ASSET: cannot split firmware.bin.$MJ_CHIP" >&2; exit 1; }
    fi
    unsquashfs -q -d "$WORK/mjrfs" "$WORK/mjpkg/rootfs.squashfs.$MJ_CHIP" \
        usr/bin/majestic usr/lib etc/init.d/S95majestic etc/sensor \
        usr/share/openipc/eula >/dev/null
    mkdir -p "$RFS/etc/sensor" "$RFS/usr/share/openipc"
    cp -a "$WORK"/mjrfs/usr/lib/libjson-c.so* "$RFS/usr/lib/"
    cp -a "$WORK/mjrfs/usr/bin/majestic" "$RFS/usr/bin/"
    cp -a "$WORK/mjrfs/etc/init.d/S95majestic" "$RFS/etc/init.d/"
    cp -a "$WORK"/mjrfs/etc/sensor/*.conf "$RFS/etc/sensor/"
    cp -a "$WORK/mjrfs/usr/share/openipc/eula" "$RFS/usr/share/openipc/"
    # neither Anyka image has OpenIPC's majestic-fonts, which the overlay
    # needs: installed as that package installs it
    mkdir -p "$RFS/usr/share/fonts/truetype"
    curl -sfL --retry 3 -o "$RFS/usr/share/fonts/truetype/OpenIPCMono-Regular.ttf" \
        https://raw.githubusercontent.com/OpenIPC/firmware/master/general/package/majestic-fonts/files/OpenIPCMono-Regular.ttf ||
        { echo "no OpenIPCMono-Regular.ttf on OpenIPC/firmware" >&2; exit 1; }
    ln -sf OpenIPCMono-Regular.ttf "$RFS/usr/share/fonts/truetype/UbuntuMono-Regular.ttf"
    [ -n "$KEEP" ] || rm -rf "$WORK/mjpkg" "$WORK/mjrfs"
fi
if [ -n "$BIN" ]; then
    cp "$BIN" "$RFS/usr/bin/majestic"
    chmod 755 "$RFS/usr/bin/majestic"
fi
[ -x "$RFS/usr/bin/majestic" ] ||
    { echo "FAIL: $NAME has no /usr/bin/majestic"; exit 1; }
# the AV100 keeps the second stream at the camera's default (off): with the
# main stream at 2560x1440 the board's reserved memory holds two encoders,
# not three (checked below)
if [ -n "${NONET:-}" ]; then V1=false; else V1=true; fi
cat > "$RFS/etc/majestic.yaml" <<EOF
system:
  logLevel: debug
video1:
  enabled: $V1
jpeg:
  enabled: true
nightMode:
  lightMonitor: true
  autoNightDelay: 5
  autoDayDelay: 5
EOF
if [ -n "${NONET:-}" ]; then
    # the checks' way in: a root shell on UART 2 (the third -serial)
    echo 'ttySAK2::respawn:-/bin/sh' >> "$RFS/etc/inittab"
    # and what the speaker check plays: two seconds of 440 Hz, s16le mono
    # at 8 kHz, which majestic resamples to the speaker's rate -- the UART
    # would take a minute to carry it in
    python3 -c '
import math, struct, sys
sys.stdout.buffer.write(b"".join(struct.pack("<h", int(12000 * math.sin(2 * math.pi * 440 * i / 8000))) for i in range(16000)))' \
        > "$RFS/root/tone440.pcm"
fi
# the codec asked for, over the customizer's (S30) and before majestic (S95);
# and day/night from the picture: the PE3020-W's customizer switches on its
# photocell (adcReadout and a threshold pair on AIN0), which the twin holds
# lit, and the check below is of the ISP's own exposure state
printf '#!/bin/sh\n[ "$1" = start ] || exit 0\ncli -s .video0.codec %s\n%s\nexit 0\n' \
    "$CODEC" 'cli -s .nightMode.adcReadout false
cli -d .nightMode.minThreshold
cli -d .nightMode.maxThreshold' > "$RFS/etc/init.d/S31codec"
chmod 755 "$RFS/etc/init.d/S31codec"
# the WebUI makes /etc/webui on any page load (p/common.cgi), and the pin
# search's journal lives there: majestic refuses to drive a pad it cannot
# first record. The checks call the API without a page, so make it here
mkdir -p "$RFS/etc/webui"
# claimed: an unclaimed camera streams nothing
HASH=$(openssl passwd -1 12345)
[ -n "$HASH" ] || { echo "openssl passwd gave no hash" >&2; exit 1; }
sed -i "s|^root:[^:]*:|root:$HASH:|" "$RFS/etc/shadow"
grep -qF "root:$HASH:" "$RFS/etc/shadow" ||
    { echo "/etc/shadow: root's password not set" >&2; exit 1; }
# majestic logs to syslog; the checks read the console
sed -i 's|^exit 0$|logread -f > /dev/console 2>\&1 \&\nexit 0|' "$RFS/etc/rc.local"
grep -q '^logread -f' "$RFS/etc/rc.local" ||
    { echo "rc.local: no exit 0 to insert before" >&2; exit 1; }
mksquashfs "$RFS" "$WORK/root.sq" -comp xz -noappend -quiet -all-root >/dev/null
[ -n "$KEEP" ] || rm -rf "$RFS"

python3 - "$WORK/nor.bin" "$UBOOT" "$KERNEL" "$WORK/root.sq" "${SPLIT_ROOT:-}" <<'PY'
import sys
nor, uboot, kernel, root, split = sys.argv[1:]
img = bytearray(b'\xff' * (8 << 20))
# fixed: the kernel at 0x50000, the root at 0x250000; split: the root right
# after the uImage, on the next 64 KiB, where U-Boot's mtdparts put it
# (firmware.bin's own uImage ends there too), and room to the chip's end
import os
rat = (0x50000 + ((os.path.getsize(kernel) + 0xFFFF) & ~0xFFFF) if split
       else 0x250000)
kroom = rat - 0x50000
rroom = (8 << 20) - rat if split else 0x500000
for path, off, room in ((uboot, 0, 0x40000), (kernel, 0x50000, kroom),
                        (root, rat, rroom)):
    data = open(path, 'rb').read()
    assert len(data) <= room, '%s: %d bytes, the slot has %d' % (path, len(data), room)
    img[off:off + len(data)] = data
open(nor, 'wb').write(img)
PY

read -r RTSP HTTP <<< "$(python3 -c '
import socket
s = [socket.socket() for _ in range(2)]
for x in s: x.bind(("127.0.0.1", 0))
print(*(x.getsockname()[1] for x in s))')"
CON=$WORK/console.log
# a UNIX socket's path must be under 108 bytes, which a --work path may not be
QMPDIR=$(mktemp -d /tmp/ak-qmp.XXXXXX)
QMP=$QMPDIR/qmp.sock
: > "$CON"
# not restrict=on: on the Anyka machines it keeps the forwarded ports'
# replies from coming back
"$QEMU" -M "$CHIP,flash-file=$WORK/nor.bin${SENSORS:+,sensors=$SENSORS}${SENSOR:+,sensor=$SENSOR}${SENSOR_RESET:+,sensor-reset=$SENSOR_RESET}${IRCUT:+,ircut-gpios=$IRCUT}${USB_POWER:+,usb-power-gpio=$USB_POWER}" -display none \
    -serial file:"$CON" ${NONET:+-serial null -serial unix:"$QMPDIR/gsh.sock",server=on,wait=off} -monitor none \
    -qmp unix:"$QMP",server=on,wait=off \
    -global ak-adda.dac-sink="$WORK/dac.raw" \
    -nic user,hostfwd=tcp:127.0.0.1:$RTSP-:554,hostfwd=tcp:127.0.0.1:$HTTP-:80 \
    ${WIFI_ARGS:-} </dev/null 2>"$WORK/qemu.err" &
QPID=$!
trap 'kill $QPID 2>/dev/null; rm -f "$QMP" "$QMPDIR/gsh.sock"; rmdir "$QMPDIR" 2>/dev/null' EXIT
DEADLINE=$((SECONDS + TIMEOUT))

# waitfor PATTERN: until the boot's one deadline
waitfor() {
    while [ $SECONDS -lt $DEADLINE ]; do
        grep -aq -E "$1" "$CON" 2>/dev/null && return 0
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
decodes() {
    local out rc=0 n err
    out=$(timeout -k 10 300 ffmpeg -nostdin -v error -progress pipe:1 \
        -rtsp_transport tcp -allowed_media_types video -i "$URL/$1" \
        -frames:v 50 -f null - \
        2>"$WORK/ffmpeg.err") || rc=$?
    n=$(printf '%s\n' "$out" | sed -n 's/^frame=//p' | tail -1)
    # ffmpeg's "Last message repeated" names no error of its own: a real
    # one that repeats has its own line above it, which is not dropped
    err=$(grep -v -e 'non monotonically increasing dts' \
        -e 'Last message repeated' "$WORK/ffmpeg.err" || true)
    [ -z "$err" ] || echo "$err" | head -3
    if [ "$rc" != 0 ] || [ -n "$err" ] || [ "${n:-0}" -lt 50 ]; then
        echo "    ($1: ffmpeg exit $rc, ${n:-0} pictures)"
        return 1
    fi
}
main_codec() {
    local got
    got=$(timeout -k 10 120 ffprobe -v error -rtsp_transport tcp -select_streams v \
        -show_entries stream=codec_name -of csv=p=0 "$URL/stream=0")
    [ "$got" = "$PROBED" ] ||
        { echo "    (main stream: '${got:-nothing}', not $PROBED)"; return 1; }
}
snapshot() {
    local want got
    want=$(timeout -k 10 120 ffprobe -v error -rtsp_transport tcp -select_streams v \
        -show_entries stream=width,height -of csv=s=x:p=0 "$URL/stream=0")
    curl -s -m 120 -u root:12345 -o "$WORK/snap.jpg" \
        "http://127.0.0.1:$HTTP/image.jpg" || return 1
    got=$(file "$WORK/snap.jpg" | grep -o 'JPEG image data.*' |
        grep -oE '[0-9]+x[0-9]+' | tail -1)     # after any JFIF density
    [ -n "$got" ] && [ "$got" = "$want" ] ||
        { echo "    (/image.jpg: '${got:-not a JPEG}', main stream '$want')"; return 1; }
}
# qom_set PATH PROPERTY VALUE: on the running machine, over QMP
qom_set() {
    python3 - "$QMP" "$@" <<'PY'
import json, socket, sys
sock, path, prop, value = sys.argv[1:]
s = socket.socket(socket.AF_UNIX)
s.connect(sock)
f = s.makefile('rw')
f.readline()                                    # the greeting
for cmd in ({'execute': 'qmp_capabilities'},
            {'execute': 'qom-set', 'arguments': {
                'path': path, 'property': prop, 'value': int(value)}}):
    f.write(json.dumps(cmd) + '\n')
    f.flush()
    while True:
        r = json.loads(f.readline())
        if 'return' in r or 'error' in r:
            break
    if 'error' in r:
        sys.exit(r['error']['desc'])
PY
}
# gauge NAME [PATH]: a value off /metrics (or /metrics/night), empty if absent
gauge() {
    curl -s -m 30 -u root:12345 "http://127.0.0.1:$HTTP${2:-/metrics}" |
        sed -n "s/^$1 \([-0-9.]*\)\$/\1/p" | head -1
}
reports_exposure() {
    local got=
    for _ in $(seq 30); do
        got=$(gauge isp_again)
        [ -n "$got" ] && return 0
        sleep 1
    done
    echo "    (/metrics has no isp_again)"
    return 1
}
# night_becomes 0|1 SECONDS: until /metrics/night says night_enabled is that
night_becomes() {
    local got=
    for _ in $(seq "$2"); do
        got=$(gauge night_enabled /metrics/night)
        [ "$got" = "$1" ] && return 0
        sleep 1
    done
    echo "    (night_enabled ${got:-absent} after $2 s; isp_again $(gauge isp_again)," \
        "isp_avelum $(gauge isp_avelum), isp_exposureismax $(gauge isp_exposureismax))"
    return 1
}
covered() { qom_set /machine/isp light 1 && night_becomes 1 120; }
uncovered() { qom_set /machine/isp light 100 && night_becomes 0 120; }
# battery_at MV PERCENT CHARGING: AIN0 at MV, and what /api/v1/battery says
battery_at() {
    local got want
    qom_set /machine/sysctrl ain0 "$1" || return 1
    want="$2 $3"
    for _ in $(seq 10); do
        got=$(curl -s -m 30 -u root:12345 "http://127.0.0.1:$HTTP/api/v1/battery" |
            jq -r '"\(.percent) \(.charging)"' 2>/dev/null)
        [ "$got" = "$want" ] && return 0
        sleep 1
    done
    echo "    (/api/v1/battery at $1 mV: '$got', want $want)"
    return 1
}
# The PE3020-W's SAR ADC has one input, AIN0, and its photocell is on it; the
# check takes it over, as a board whose battery divider is there would
# (OpenIPC/majestic#421: 1250 mV empty, 1650 full, above it the charger).
battery_set() {
    curl -s -m 30 -u root:12345 -X POST -H 'Content-Type: application/json' \
        -d '{"battery":{"adcChannel":0,"emptyMv":1250,"fullMv":1650,"chargingMv":1660}}' \
        "http://127.0.0.1:$HTTP/api/v1/config" >/dev/null
}
no_battery() {
    [ "$(curl -s -m 30 -o /dev/null -w '%{http_code}' -u root:12345 \
        "http://127.0.0.1:$HTTP/api/v1/battery")" = 404 ]
}
# isp.hdr: hlg (OpenIPC/majestic#419): a pipeline rebuild, after which the
# ISP holds the HLG curve and every SPS says so
colour_of() {
    timeout -k 10 120 ffprobe -v error -rtsp_transport tcp -select_streams v \
        -show_entries stream=color_primaries,color_transfer,color_space \
        -of csv=p=0 "$URL/stream=0"
}
sdr_labelled() {
    local got
    # a stream ffprobe could not read says nothing about its label
    got=$(colour_of) && [ -n "$got" ] ||
        { echo "    (ffprobe read no colour fields from stream=0)"; return 1; }
    case $got in *arib-std-b67*) echo "    (SDR labelled: $got)"; return 1 ;; esac
}
hlg_labelled() {
    local got=
    curl -s -m 30 -u root:12345 -X POST -H 'Content-Type: application/json' \
        -d '{"isp":{"hdr":"hlg"}}' "http://127.0.0.1:$HTTP/api/v1/config" \
        >/dev/null || return 1
    # its own minute: the boot's deadline may have passed by now
    for _ in $(seq 60); do
        grep -aq 'isp.hdr: HLG' "$CON" && break
        sleep 1
    done
    grep -aq 'isp.hdr: HLG' "$CON" ||
        { echo "    (majestic never said isp.hdr: HLG)"; return 1; }
    for _ in $(seq 30); do
        got=$(colour_of)
        [ "$got" = "bt709,arib-std-b67,bt709" ] && return 0
        sleep 2
    done
    echo "    (main stream's colour: '${got:-nothing}')"
    return 1
}
# Audio (OpenIPC/majestic#418): the twin's codec plays a 1 kHz sine into the
# ADC and records the DAC. A tone's frequency by its zero crossings, so the
# check needs no numpy: tone_hz FILE CHANNELS RATE
tone_hz() {
    python3 - "$@" <<'PY'
import struct, sys
path, ch, rate = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
d = open(path, 'rb').read()
n = len(d) // (2 * ch)
s = struct.unpack('<%dh' % (n * ch), d[:2 * n * ch])[0::ch]
loud = [i for i, v in enumerate(s) if abs(v) > 1000]
s = s[loud[0]:loud[-1]] if loud else []
if len(s) < rate / 2:
    print(0)
    sys.exit()
zc = sum(1 for a, b in zip(s, s[1:]) if (a < 0) != (b < 0))
print(round(zc / 2 / (len(s) / rate)))
PY
}
near() { [ "$1" -ge $(($2 * 97 / 100)) ] && [ "$1" -le $(($2 * 103 / 100)) ]; }
audio_on() {
    curl -s -m 30 -u root:12345 -X POST -H 'Content-Type: application/json' \
        -d '{"audio":{"enabled":true,"srate":8000,"outputEnabled":true}}' \
        "http://127.0.0.1:$HTTP/api/v1/config" >/dev/null || return 1
    for _ in $(seq 60); do
        grep -aq -e 'Audio in from' -e 'Audio is enabled but did not start' \
            "$CON" && return 0
        sleep 1
    done
    echo "    (majestic said nothing about audio)"
    return 1
}
mic_tone() {
    local hz
    rm -f "$WORK/mic.raw"
    timeout -k 10 120 ffmpeg -nostdin -v error -rtsp_transport tcp \
        -i "$URL/stream=0" -vn -t 6 -ac 1 -ar 8000 -f s16le -y "$WORK/mic.raw" \
        2>>"$WORK/ffmpeg.err"
    hz=$(tone_hz "$WORK/mic.raw" 1 8000)
    near "$hz" 1000 || { echo "    (the stream's audio: ${hz:-no} Hz, not 1000)"; return 1; }
}
speaker_tone() {
    local hz
    python3 -c '
import math, struct, sys
sys.stdout.buffer.write(b"".join(struct.pack("<h", int(12000 * math.sin(2 * math.pi * 440 * i / 8000))) for i in range(16000)))' \
        > "$WORK/tone.pcm"
    : > "$WORK/dac.raw"
    curl -s -m 60 -u root:12345 --data-binary @"$WORK/tone.pcm" \
        -H 'Content-Type: application/octet-stream' \
        "http://127.0.0.1:$HTTP/play_audio" >/dev/null || return 1
    sleep 4
    hz=$(tone_hz "$WORK/dac.raw" 2 8000)
    near "$hz" 440 || { echo "    (the DAC played ${hz:-nothing} Hz, not 440)"; return 1; }
}
# The microphone's level and DC (OpenIPC/majestic#425): two seconds of
# /audio.pcm, raw s16le mono at 8 kHz; prints "MEAN AC_RMS_DBFS"
pcm_stats() {
    curl -s -m 4 -u root:12345 -o "$WORK/pcm.raw" "http://127.0.0.1:$HTTP/audio.pcm"
    python3 - "$WORK/pcm.raw" <<'PY'
import math, struct, sys
d = open(sys.argv[1], 'rb').read()
n = len(d) // 2
s = struct.unpack('<%dh' % n, d[:2 * n])[-16000:]
if len(s) < 8000:
    print('0 -999')
    sys.exit()
m = sum(s) / len(s)
r = math.sqrt(sum((v - m) ** 2 for v in s) / len(s))
print('%d %.1f' % (round(m), 20 * math.log10(max(r, 1) / 32767)))
PY
}
cfg() {
    curl -s -m 30 -u root:12345 -X POST -H 'Content-Type: application/json' \
        -d "$1" "http://127.0.0.1:$HTTP/api/v1/config" >/dev/null
}
# waitlog COUNT_BEFORE PATTERN: until PATTERN appears past COUNT_BEFORE lines
waitlog() {
    for _ in $(seq 60); do
        [ "$(grep -ac -- "$2" "$CON")" -gt "$1" ] && return 0
        sleep 1
    done
    return 1
}
L50=
# audio.volume, live: up to 50 the codec's analog gain, 50 being 7 of 7 (the
# kernel's own) and 25 being 4, three steps of 3.4 dB down (the twin's model
# of them); above 50, up to +12 dB in software, so 75 is +6 dB
mic_gain() {
    local m l n
    read -r m L50 <<<"$(pcm_stats)"
    n=$(grep -ac 'microphone level 25: analog gain 4 of 7' "$CON")
    cfg '{"audio":{"volume":25}}'
    waitlog "$n" 'microphone level 25: analog gain 4 of 7' ||
        { echo "    (no live microphone level 25)"; return 1; }
    sleep 1
    read -r m l <<<"$(pcm_stats)"
    python3 -c "import sys; d = $L50 - $l; sys.exit(0 if 8.7 < d < 11.7 else 1)" ||
        { echo "    (volume 50: $L50 dBFS, 25: $l dBFS)"; return 1; }
    n=$(grep -ac 'microphone level 75: +6.0 dB in software' "$CON")
    cfg '{"audio":{"volume":75}}'
    waitlog "$n" 'microphone level 75: +6.0 dB in software' ||
        { echo "    (no live microphone level 75)"; return 1; }
    sleep 1
    read -r m l <<<"$(pcm_stats)"
    python3 -c "import sys; d = $l - $L50; sys.exit(0 if 4.5 < d < 6.5 else 1)" ||
        { echo "    (volume 50: $L50 dBFS, 75: $l dBFS)"; return 1; }
}
# and the boost raises the sound, not the offset: at 100 without audio.vqe
# the -630 would be -2500 multiplied as it came; it is taken out first. The
# tone is at -9 dBFS, so +12 dB saturates it: it rises, but by less
boost_no_dc() {
    local m l n
    n=$(grep -ac 'microphone level 100: +12.0 dB in software' "$CON")
    cfg '{"audio":{"volume":100}}'
    waitlog "$n" 'microphone level 100: +12.0 dB in software' ||
        { echo "    (no live microphone level 100)"; return 1; }
    sleep 2
    read -r m l <<<"$(pcm_stats)"
    [ "${m#-}" -le 40 ] || { echo "    (DC $m at volume 100)"; return 1; }
    python3 -c "import sys; d = $l - $L50; sys.exit(0 if 6 < d < 12.5 else 1)" ||
        { echo "    (volume 50: $L50 dBFS, 100: $l dBFS)"; return 1; }
}
# the ADC's offset, -630 at gain 7 on a V3089-V2: there without audio.vqe
adc_dc_raw() {
    local m l
    cfg '{"audio":{"volume":50}}'
    sleep 2
    read -r m l <<<"$(pcm_stats)"
    [ "$m" -le -560 ] && [ "$m" -ge -700 ] ||
        { echo "    (DC $m, not about -630)"; return 1; }
}
# audio.vqe with the high-pass alone: the offset goes, the tone stays
vqe_hpf() {
    local m l n
    n=$(grep -ac 'Audio VQE in software' "$CON")
    cfg '{"audio":{"vqe":true,"hpf":true,"anr":false,"agc":false}}'
    waitlog "$n" 'Audio VQE in software' ||
        { echo "    (majestic never started the VQE)"; return 1; }
    sleep 2
    read -r m l <<<"$(pcm_stats)"
    [ "${m#-}" -le 20 ] || { echo "    (DC $m after the high-pass)"; return 1; }
    python3 -c "import sys; sys.exit(0 if abs($l - $L50) < 1.0 else 1)" ||
        { echo "    (the tone: $l dBFS, $L50 before)"; return 1; }
}
# and its AGC brings a quiet microphone up: volume 0 is 7 steps (23.8 dB)
# down; at most +20 dB back, toward -6 dBFS
vqe_agc() {
    local m quiet loud n
    cfg '{"audio":{"volume":0}}'
    sleep 3
    read -r m quiet <<<"$(pcm_stats)"
    n=$(grep -ac 'Audio VQE in software' "$CON")
    cfg '{"audio":{"agc":true,"agcTargetLevel":-6,"agcMaxGain":20,"agcNoiseFloor":-42}}'
    waitlog "$n" 'Audio VQE in software' ||
        { echo "    (majestic never restarted the VQE)"; return 1; }
    sleep 6
    read -r m loud <<<"$(pcm_stats)"
    cfg '{"audio":{"vqe":false,"volume":50}}'
    python3 -c "import sys; d = $loud - $quiet; sys.exit(0 if 15 < d < 21 else 1)" ||
        { echo "    (volume 0: $quiet dBFS, with the AGC: $loud dBFS)"; return 1; }
}
# and with no card, a live level is nothing to set rather than a failure:
# saving one must not rebuild the pipeline, which could not grow a codec
volume_no_rebuild() {
    local r n
    r=$(grep -ac 'live setter could not carry the change' "$CON")
    n=$(grep -ac 'applied without rebuilding the pipeline' "$CON")
    cfg '{"audio":{"volume":30}}'
    waitlog "$n" 'applied without rebuilding the pipeline' ||
        { echo "    (audio.volume 30 was not applied live)"; return 1; }
    [ "$(grep -ac 'live setter could not carry the change' "$CON")" = "$r" ] ||
        { echo "    (the save rebuilt the pipeline)"; return 1; }
}
audio_refused() {
    grep -aq 'Audio is enabled but did not start' "$CON" &&
        ! grep -aq 'Audio in from' "$CON"
}
# sat: the mean saturation of /image.jpg, by ffmpeg's signalstats
sat() {
    curl -s -m 60 -u root:12345 -o "$WORK/sat.jpg" "http://127.0.0.1:$HTTP/image.jpg" &&
        ffmpeg -nostdin -v error -i "$WORK/sat.jpg" -vf signalstats,metadata=print:file=- \
            -f null - 2>/dev/null | sed -n 's/.*SATAVG=\([0-9]*\).*/\1/p' | head -1
}
# An infrared night is grey (OpenIPC/majestic#423): the tuning's night style,
# whose YUV effect has no chroma; the day brings the colour back, and both
# streams go on through the switches
night_grey() {
    local s
    # by hand: the light monitor would take a lit scene straight back to day
    curl -s -m 30 -u root:12345 -X POST -H 'Content-Type: application/json' \
        -d '{"nightMode":{"lightMonitor":false}}' \
        "http://127.0.0.1:$HTTP/api/v1/config" >/dev/null
    sleep 3
    curl -s -m 30 -u root:12345 -o /dev/null "http://127.0.0.1:$HTTP/night/on"
    sleep 5
    s=$(sat)
    [ "${s:-99}" -le 1 ] || { echo "    (/image.jpg at night: saturation ${s:-unknown})"; return 1; }
}
day_colour() {
    local s
    curl -s -m 30 -u root:12345 -o /dev/null "http://127.0.0.1:$HTTP/night/off"
    sleep 5
    s=$(sat)
    [ "${s:-0}" -ge 10 ] || { echo "    (/image.jpg by day: saturation ${s:-unknown})"; return 1; }
}
# sides: the mean luma of /image.jpg's left and right quarters. The bars run
# from white to black, so a mirrored picture is the darker on the left
sides() {
    local l r
    curl -s -m 60 -u root:12345 -o "$WORK/side.jpg" "http://127.0.0.1:$HTTP/image.jpg" || return 1
    l=$(ffmpeg -nostdin -v error -i "$WORK/side.jpg" -vf crop=iw/4:ih:0:0,signalstats,metadata=print:file=- \
        -f null - 2>/dev/null | sed -n 's/.*YAVG=\([0-9]*\).*/\1/p' | head -1)
    r=$(ffmpeg -nostdin -v error -i "$WORK/side.jpg" -vf crop=iw/4:ih:iw*3/4:0,signalstats,metadata=print:file=- \
        -f null - 2>/dev/null | sed -n 's/.*YAVG=\([0-9]*\).*/\1/p' | head -1)
    echo "${l:-0} ${r:-0}"
}
mirror_set() {
    curl -s -m 30 -u root:12345 -X POST -H 'Content-Type: application/json' \
        -d "{\"image\":{\"mirror\":$1}}" "http://127.0.0.1:$HTTP/api/v1/config" >/dev/null
    sleep 3
}
mirrored() {
    local l r
    read -r l r <<<"$(sides)"
    [ "$l" -lt "$r" ] || { echo "    (/image.jpg $1: left quarter luma $l, right $r: not mirrored)"; return 1; }
}
# A night style reloads the ISP from the tuning file, mirror and flip with
# it on the kernels that turn the picture through the ISP control node:
# image.mirror must come back with it (review of OpenIPC/majestic#423)
mirror_at_night() {
    local rc=0
    mirror_set true
    mirrored 'with image.mirror on' || rc=1
    curl -s -m 30 -u root:12345 -o /dev/null "http://127.0.0.1:$HTTP/night/on"
    sleep 5
    [ $rc != 0 ] || mirrored 'at night' || rc=1
    curl -s -m 30 -u root:12345 -o /dev/null "http://127.0.0.1:$HTTP/night/off"
    sleep 5
    [ $rc != 0 ] || mirrored 'by day again' || rc=1
    mirror_set false
    return $rc
}
monitor_kept() {
    ! grep -a 'reports no exposure state' "$CON"
}
codecs_offered() {
    local got
    got=$(curl -s -m 60 -u root:12345 \
        "http://127.0.0.1:$HTTP/api/v1/config.schema.json" |
        jq -r '[.properties.video0.properties.codec.enum[]] | join(" ")') ||
        return 1
    [ "$got" = "$OFFERED" ] ||
        { echo "    (video0.codec offers '${got:-nothing}', not '$OFFERED')"; return 1; }
}
sub_auto() {
    local got
    got=$(timeout -k 10 120 ffprobe -v error -rtsp_transport tcp -select_streams v \
        -show_entries stream=width,height -of csv=s=x:p=0 "$URL/stream=1")
    [ "$got" = "$SUB_AUTO" ] ||
        { echo "    (second stream at its automatic size: '${got:-nothing}', not $SUB_AUTO)"; return 1; }
}
no_sdk_error() {
    ! grep -aE 'Cannot start SDK|no encoder interrupt' "$CON"
}

# P pictures as clean as the I pictures (OpenIPC/majestic#521). An Allegro
# core given an L2 prefetch window larger than its L2 -- 0x48000 on the
# EV330, which has 0x28000 -- predicts from reference rows that have been
# overwritten: coloured blocks wherever a vector reaches far, until the next
# I picture. The test pattern moves sideways only, so the ISP plays a scene
# that scrolls up 28 rows a frame (qom-set /machine/isp play, ak-isp.c): a
# smooth colour texture, 960x540 stretched over the sensor, which repeats
# every 20 frames, under a still band whose five cells give the frame's
# number in the cycle (majestic codes what the encoder keeps up with, not
# every frame). An I picture and the last P picture before it with the same
# number then show the same frame: every macroblock of the two must agree
# within 32 levels (Y, Cb or Cr; the twin's P pictures of the scene come
# within 23 where the L2 holds the window, and corrupt blocks differ by 70
# and more).
vscroll_make() {
    python3 - "$1" <<'PY2'
import math, sys
W, H, K, STEP = 960, 540, 20, 14
T = K * STEP                        # the texture's period, in rows
def row(Y):
    return bytes(max(16, min(235, int(128 + 55 * math.sin(2 * math.pi * (x / 320 + Y / T))
                                     + 35 * math.cos(2 * math.pi * (x / 150 - 2 * Y / T)))))
                 for x in range(W))
def crow(Y, ph, px):
    return bytes(max(16, min(240, int(128 + 60 * math.sin(2 * math.pi * (x / px + Y / (T // 2)) + ph))))
                 for x in range(W // 2))
ly = [row(Y) for Y in range(T)]
lu = [crow(Y, 0, 200) for Y in range(T // 2)]
lv = [crow(Y, 2.1, 260) for Y in range(T // 2)]
BAND = 32                           # rows: the frame number, still
with open(sys.argv[1], 'wb') as f:
    f.write(b'YUV4MPEG2 W%d H%d F25:1 Ip A1:1 C420jpeg\n' % (W, H))
    for k in range(K):
        cells = bytes(235 if (k >> (4 - x * 5 // W)) & 1 else 16 for x in range(W))
        f.write(b'FRAME\n')
        f.write(cells * BAND)
        f.write(b''.join(ly[(y + STEP * k) % T] for y in range(BAND, H)))
        f.write(bytes([128]) * (W // 2 * BAND // 2))
        f.write(b''.join(lu[(y + STEP // 2 * k) % (T // 2)] for y in range(BAND // 2, H // 2)))
        f.write(bytes([128]) * (W // 2 * BAND // 2))
        f.write(b''.join(lv[(y + STEP // 2 * k) % (T // 2)] for y in range(BAND // 2, H // 2)))
PY2
}
qmp_exec() {        # qmp_exec COMMAND: a QMP command with no arguments
    python3 - "$QMP" "$1" <<'PY2'
import json, socket, sys
s = socket.socket(socket.AF_UNIX)
s.connect(sys.argv[1])
f = s.makefile('rw')
f.readline()
for cmd in ({'execute': 'qmp_capabilities'}, {'execute': sys.argv[2]}):
    f.write(json.dumps(cmd) + '\n')
    f.flush()
    while True:
        r = json.loads(f.readline())
        if 'return' in r or 'error' in r:
            break
    if 'error' in r:
        sys.exit(r['error']['desc'])
PY2
}
qom_set_str() {     # qom_set_str PATH PROPERTY STRING
    python3 - "$QMP" "$@" <<'PY2'
import json, socket, sys
sock, path, prop, value = sys.argv[1:]
s = socket.socket(socket.AF_UNIX)
s.connect(sock)
f = s.makefile('rw')
f.readline()
for cmd in ({'execute': 'qmp_capabilities'},
            {'execute': 'qom-set', 'arguments': {
                'path': path, 'property': prop, 'value': value}}):
    f.write(json.dumps(cmd) + '\n')
    f.flush()
    while True:
        r = json.loads(f.readline())
        if 'return' in r or 'error' in r:
            break
    if 'error' in r:
        sys.exit(r['error']['desc'])
PY2
}
p_clean() {
    local rc=0
    vscroll_make "$WORK/vscroll.y4m" || return 1
    qom_set_str /machine/isp play "$WORK/vscroll.y4m" || return 1
    sleep 8                         # the AE settles on the new scene
    rm -f "$WORK/pclean.yuv"
    timeout -k 10 300 ffmpeg -nostdin -v info -rtsp_transport tcp \
        -allowed_media_types video -i "$URL/stream=0" -frames:v 200 \
        -vf scale=480:270:flags=area,showinfo -fps_mode passthrough -pix_fmt yuv420p \
        -f rawvideo -y "$WORK/pclean.yuv" 2>"$WORK/pclean.log" || rc=1
    qom_set_str /machine/isp play "" || rc=1
    [ $rc = 0 ] || { echo "    (ffmpeg could not record the main stream)"; return 1; }
    python3 - "$WORK/pclean.yuv" "$WORK/pclean.log" <<'PY2'
import re, sys
W, H = 480, 270                     # a macroblock is 4x4 here
FS = W * H * 3 // 2
data = open(sys.argv[1], 'rb').read()
types = re.findall(r'\btype:([IPB])\b', open(sys.argv[2], errors='replace').read())
n = min(len(data) // FS, len(types))
fr = [data[i * FS:(i + 1) * FS] for i in range(n)]
BAND = 4                            # macroblock rows of the still band
def number(a):                      # the five cells, at the band's middle
    return sum((a[8 * W + W * (2 * c + 1) // 10] > 128) << (4 - c) for c in range(5))
def blocks(a, b):
    bad, worst = 0, 0
    for by in range(BAND, H // 4):
        for bx in range(W // 4):
            e = []
            e.append(sum(abs(a[(by * 4 + y) * W + bx * 4 + x] - b[(by * 4 + y) * W + bx * 4 + x])
                         for y in range(4) for x in range(4)) / 16)
            for pl in (W * H, W * H * 5 // 4):
                e.append(sum(abs(a[pl + (by * 2 + y) * (W // 2) + bx * 2 + x] -
                                 b[pl + (by * 2 + y) * (W // 2) + bx * 2 + x])
                             for y in range(2) for x in range(2)) / 4)
            m = max(e)
            worst = max(worst, m)
            bad += m > 32
    return bad, worst
num = [number(a) for a in fr]
checked, failed = 0, 0
for i in range(n):
    if types[i] != 'I':
        continue
    cand = [j for j in range(max(0, i - 60), i)
            if types[j] == 'P' and num[j] == num[i]]
    if not cand:
        continue
    j = cand[-1]
    bad, worst = blocks(fr[i], fr[j])
    checked += 1
    print('    (I picture %d against P picture %d, both frame %d of the cycle: '
          '%d of %d macroblocks differ by more than 32, the worst by %.0f)' %
          (i, j, num[i], bad, (W // 4) * (H // 4 - BAND), worst))
    failed += bad > 0
if checked < 2:
    print('    (%d pictures, %d I pictures far enough in to compare)' % (n, checked))
    sys.exit(1)
sys.exit(1 if failed else 0)
PY2
}

# stat KEY: one signalstats average of /image.jpg (YAVG, VAVG, SATAVG)
stat() {
    curl -s -m 60 -u root:12345 -o "$WORK/stat.jpg" "http://127.0.0.1:$HTTP/image.jpg" &&
        ffmpeg -nostdin -v error -i "$WORK/stat.jpg" -vf signalstats,metadata=print:file=- \
            -f null - 2>/dev/null | sed -n "s/.*$1=\([0-9]*\).*/\1/p" | head -1
}
image_live() {      # image_live QUERY: POST /api/v1/image, then a frame or two
    curl -s -m 30 -u root:12345 -o /dev/null "http://127.0.0.1:$HTTP/api/v1/image?$1"
    sleep 3
}
schema() {
    curl -s -m 60 -u root:12345 "http://127.0.0.1:$HTTP/api/v1/config.schema.json"
}
# qom_get PATH PROPERTY: the value, over QMP; fails (and says why) on a
# QMP error, or a monitor that does not answer within 10 s
qom_get() {
    python3 - "$QMP" "$@" <<'PY'
import json, socket, sys
sock, path, prop = sys.argv[1:]
try:
    s = socket.socket(socket.AF_UNIX)
    s.settimeout(10)
    s.connect(sock)
    f = s.makefile('rw')
    f.readline()
    for cmd in ({'execute': 'qmp_capabilities'},
                {'execute': 'qom-get', 'arguments': {'path': path, 'property': prop}}):
        f.write(json.dumps(cmd) + '\n')
        f.flush()
        while True:
            line = f.readline()
            if not line:
                sys.exit('qom-get %s %s: the monitor closed' % (path, prop))
            r = json.loads(line)
            if 'return' in r or 'error' in r:
                break
        if 'error' in r:
            sys.exit('qom-get %s %s: %s' % (path, prop, r['error']['desc']))
except OSError as e:
    sys.exit('qom-get %s %s: %s' % (path, prop, e))
print(r['return'])
PY
}
# gmin: the WebUI pin search's statistic on /image.jpg (ircut-check.js
# stats()): of the pixels neither dark nor clipped, on a 160x90 thumbnail,
# the share whose green is the smallest channel. An open filter takes it
# to ~1; the search calls a change of 0.25 a hit. Fails, rather than
# printing a number, without a whole thumbnail with a picture in it: a
# snapshot that did not come scored 0, and the next one looked like a hit
gmin() {
    curl -sf -m 60 -u root:12345 -o "$WORK/ir.jpg" "http://127.0.0.1:$HTTP/image.jpg" ||
        { echo "    (/image.jpg: no snapshot)"; return 1; }
    ffmpeg -nostdin -v error -i "$WORK/ir.jpg" -vf scale=160:90 -f rawvideo \
        -pix_fmt rgb24 -y "$WORK/ir.rgb" 2>/dev/null ||
        { echo "    (/image.jpg: does not decode)"; return 1; }
    python3 - "$WORK/ir.rgb" <<'PY'
import sys
d = open(sys.argv[1], 'rb').read()
if len(d) != 160 * 90 * 3:
    sys.exit('    (/image.jpg: a %d-byte thumbnail)' % len(d))
n = v = 0
for i in range(0, len(d), 3):
    r, g, b = d[i], d[i + 1], d[i + 2]
    mx = max(r, g, b)
    if mx <= 15 or mx >= 247:
        continue
    n += 1
    v += g <= min(r, b)
if n < 160 * 90 // 4:
    sys.exit('    (/image.jpg: %d usable pixels of %d)' % (n, 160 * 90))
print('%.3f' % (v / n))
PY
}
# The pads the EV200's IR-cut coil is on are not a kernel driver's
# The filter's pads: OUT (night) and, on a bridge, IN (day)
IR_OUT=${IRCUT:-42}
IR_OUT=${IR_OUT%%:*}
IR_IN=
case $IRCUT in *:*) IR_IN=${IRCUT#*:} ;; esac
ircut_pads_free() {
    local map held
    map=$(curl -sf -m 30 -u root:12345 "http://127.0.0.1:$HTTP/api/v1/gpio") &&
        jq -e '.held | type == "array"' <<<"$map" >/dev/null ||
        { echo "    (/api/v1/gpio: no pad map with a held list)"; return 1; }
    held=$(jq -r --argjson a "$IR_OUT" --argjson b "${IR_IN:-$IR_OUT}" \
        '[.held[] | select(.pin == $a or .pin == $b) | "\(.pin) \(.owner)"] | join(", ")' <<<"$map") ||
        return 1
    [ -z "$held" ] ||
        { echo "    (held by the kernel: $held)"; return 1; }
}
# pair_pulse DRIVE LOW: the pin search's pulse; whether majestic drove it
pair_pulse() {
    curl -s -m 30 -u root:12345 -X POST \
        "http://127.0.0.1:$HTTP/api/v1/gpio?pair=$1,$2&ms=120" | jq -r .done
}
ircut_search_hit() {
    local before after done pos rc=0
    before=$(gmin) || { echo "$before"; return 1; }
    done=$(pair_pulse "$IR_OUT" "$IR_IN")
    sleep 2
    after=$(gmin) || { echo "$after"; rc=1; }
    pos=$(qom_get /machine/isp ircut-pos) || rc=1
    pair_pulse "$IR_IN" "$IR_OUT" >/dev/null    # back in, whatever the verdict
    sleep 2
    [ $rc = 0 ] && [ "$done" = true ] && [ "$pos" = out ] &&
        python3 -c "import sys; sys.exit(not $after - $before >= 0.25)" ||
        { echo "    (pair $IR_OUT,$IR_IN: done $done, filter $pos, gmin $before -> $after)"; return 1; }
    pos=$(qom_get /machine/isp ircut-pos) || return 1
    [ "$pos" = in ] || { echo "    (pair $IR_IN,$IR_OUT left the filter $pos)"; return 1; }
    echo "    (gmin $before -> $after)"
}
# On one pad majestic holds the level, and the filter stays out only for as
# long as it does: so the night position is read again a while later
ircut_night() {
    local on held off pins="\"irCutPin1\":$IR_OUT"
    [ -z "$IR_IN" ] || pins="$pins,\"irCutPin2\":$IR_IN"
    curl -s -m 30 -u root:12345 -X POST -H 'Content-Type: application/json' \
        -d "{\"nightMode\":{$pins}}" \
        "http://127.0.0.1:$HTTP/api/v1/config" >/dev/null
    sleep 3
    curl -s -m 30 -u root:12345 -o /dev/null "http://127.0.0.1:$HTTP/night/on"
    sleep 3
    on=$(qom_get /machine/isp ircut-pos) || return 1
    sleep 5
    held=$(qom_get /machine/isp ircut-pos) || return 1
    curl -s -m 30 -u root:12345 -o /dev/null "http://127.0.0.1:$HTTP/night/off"
    sleep 3
    off=$(qom_get /machine/isp ircut-pos) || return 1
    [ "$on $held $off" = "out out in" ] ||
        { echo "    (filter at night: $on, 5 s later: $held, by day: $off)"; return 1; }
}
# The pad map from ipctool's tables (OpenIPC/majestic#438): the EV200's 79
pins_mapped() {
    local got
    got=$(curl -s -m 30 -u root:12345 "http://127.0.0.1:$HTTP/api/v1/pinmux" |
        jq -r '"\(.have) \(.pads | length)"')
    [ "$got" = "true 79" ] ||
        { echo "    (/api/v1/pinmux: have, pads = '${got:-nothing}')"; return 1; }
}
# image.contrast, hue, saturation, luminance on the ISP's YUV effect, live
# (OpenIPC/majestic#442): saturation 0 is grey, 50 the colour again, and
# luminance 75 lifts the picture 50 codes
picture_live() {
    local live s0 s1 y0 y1
    live=$(schema | jq -r '[.properties.image.properties | .contrast, .hue,
        .saturation, .luminance | .["x-live"]] | all')
    [ "$live" = true ] || { echo "    (image.* are not all live)"; return 1; }
    image_live saturation=0; s0=$(stat SATAVG)
    image_live saturation=50; s1=$(stat SATAVG)
    y0=$(stat YAVG); image_live luminance=75; y1=$(stat YAVG)
    image_live luminance=50
    [ "${s0:-99}" -le 1 ] && [ "${s1:-0}" -ge 10 ] &&
        [ $((${y1:-0} - ${y0:-0})) -ge 30 ] ||
        { echo "    (saturation 0 / 50: ${s0:-?} / ${s1:-?}; luma at luminance 50 / 75: ${y0:-?} / ${y1:-?})"; return 1; }
}
# isp.exposure and isp.aGain cap the AE (OpenIPC/majestic#443): a tenth of
# a millisecond at 1x cannot light the scene, and cleared they give the
# tuning's limits back. Majestic keeps the ceiling to one of the tuning's
# exposure steps at the least (the kernel divides by it), which is 10 ms on
# the PE3020-W's JX-F37 tuning: a quarter darker is what is asked.
ae_capped() {
    local y0 y1 y2
    y0=$(stat YAVG)
    cfg '{"isp":{"exposure":0.1,"aGain":1,"ispGain":1}}'; sleep 6; y1=$(stat YAVG)
    cfg '{"isp":{"exposure":null,"aGain":null,"ispGain":null}}'; sleep 10; y2=$(stat YAVG)
    [ "${y1:-255}" -lt $((${y0:-0} * 3 / 4)) ] && [ "${y2:-0}" -gt $((${y0:-0} * 3 / 4)) ] ||
        { echo "    (luma: ${y0:-?}, capped ${y1:-?}, cleared ${y2:-?})"; return 1; }
}
# isp.awbMode manual with a red gain against green: the picture turns red
wb_manual() {
    local v0 v1
    v0=$(stat VAVG)
    cfg '{"isp":{"awbMode":"manual","awbGains":"3,1"}}'; sleep 4; v1=$(stat VAVG)
    cfg '{"isp":{"awbMode":"auto","awbGains":null}}'; sleep 4
    [ "${v1:-0}" -ge $((${v0:-255} + 8)) ] ||
        { echo "    (Cr: auto ${v0:-?}, manual R 3 ${v1:-?})"; return 1; }
}
# Corridor mode (OpenIPC/majestic#444), where the kernel's ak-venc can turn
# the picture (V4L2_CID_ROTATE, OpenIPC/linux#394): the streams and the
# snapshot stand on end, and turn back
dims() {
    timeout -k 10 120 ffprobe -v error -rtsp_transport tcp -select_streams v \
        -show_entries stream=width,height -of csv=s=x:p=0 "$URL/$1"
}
turn_sizes() {
    m=$(dims stream=0); s=$(dims stream=1)
    curl -s -m 60 -u root:12345 -o "$WORK/rot.jpg" "http://127.0.0.1:$HTTP/image.jpg"
    j=$(ffprobe -v error -show_entries stream=width,height -of csv=s=x:p=0 "$WORK/rot.jpg")
    echo "$m $s $j"
}
turned() {
    local m s j up back
    cfg '{"image":{"rotate":"90"}}'
    waitfor 'video0 720x1280' || true
    sleep 5
    up=$(turn_sizes)
    # and back: the same three the camera's way round again
    cfg '{"image":{"rotate":"0"}}'
    sleep 10
    back=$(turn_sizes)
    [ "$up / $back" = "720x1280 360x640 720x1280 / 1280x720 640x360 1280x720" ] ||
        { echo "    (rotate 90: $up; rotate 0: $back)"; return 1; }
}
# The picture keys over a rebuild: the tuning is loaded again, and the keys
# have to be put back over it (image.rotate is the rebuild at hand)
kept_over_rebuild() {
    local y0 y1 y2
    y0=$(stat YAVG)
    cfg '{"image":{"luminance":90}}'; sleep 4; y1=$(stat YAVG)
    local n0 i
    n0=$(grep -ac 'video0 720x1280' "$CON")
    cfg '{"image":{"rotate":"90"}}'
    for i in $(seq 1 90); do
        [ "$(grep -ac 'video0 720x1280' "$CON")" -gt "$n0" ] && break
        sleep 1
    done
    sleep 8; y2=$(stat YAVG)
    cfg '{"image":{"rotate":"0","luminance":null}}'; sleep 10
    [ "${y1:-0}" -ge $((${y0:-255} + 30)) ] && [ "${y2:-0}" -ge $((${y1:-255} - 8)) ] ||
        { echo "    (luma: $y0, luminance 90 $y1, after the rebuild $y2)"; return 1; }
}
can_turn() {
    [ "$(schema | jq -r '.properties.image.properties.rotate != null')" = true ]
}

# The overlay (OpenIPC/majestic#495, #511): two lines in opposite corners on
# a solid plate, which the AV100 draws in two of the ISP's regions. Each
# rectangle /api/v1/osd reports for the main stream (bar majestic's own mark)
# must show in the picture as the plate (mostly dark) with the text on it:
# bright pixels that are not there with the overlay off, whatever the
# picture behind it.
osd_rects_main() {
    curl -s -m 30 -u root:12345 "http://127.0.0.1:$HTTP/api/v1/osd" |
        jq -r '.overlays[] | select(.chn == 0 and (.mark | not)) | .rect | map(tostring) | join(" ")'
}
# rect_shown ON OFF X Y W H: the overlay's rectangle in the picture with it
# (ON) and without (OFF): mostly the plate (luma < 40), with text on it
# (> 200), and unlike the picture without it (mean difference >= 20,
# whatever was behind it). Prints the three numbers; true when all hold.
rect_shown() {
    local a b rc
    a=$(mktemp) b=$(mktemp)
    ffmpeg -nostdin -v error -i "$1" -vf "crop=$5:$6:$3:$4,format=gray" -f rawvideo -y "$a" 2>/dev/null
    ffmpeg -nostdin -v error -i "$2" -vf "crop=$5:$6:$3:$4,format=gray" -f rawvideo -y "$b" 2>/dev/null
    python3 - "$a" "$b" <<'PY'
import sys
on, off = (open(p, 'rb').read() for p in sys.argv[1:3])
n = min(len(on), len(off)) or 1
dark = sum(1 for v in on[:n] if v < 40) * 100 // n
text = sum(1 for v in on[:n] if v > 200) * 1000 // n
diff = sum(abs(x - y) for x, y in zip(on[:n], off[:n])) // n
print('plate %d%%, text %d per mille, %d from the picture without it' % (dark, text, diff))
sys.exit(0 if dark >= 40 and text >= 20 and diff >= 20 else 1)
PY
    rc=$?
    rm -f "$a" "$b"
    return $rc
}
osd_shown() {
    local rects n=0 r x y w h ok=0
    cfg '{"osd":{"enabled":true,"template":"TWIN OSD %H:%M:%S","anchor":"top-left","bgAlpha":100,"overlays":{"1":{"template":"SECOND 0123456789","anchor":"bottom-right","bgAlpha":100}}}}'
    sleep 8
    rects=$(osd_rects_main)
    curl -s -m 60 -u root:12345 -o "$WORK/osd_on.jpg" "http://127.0.0.1:$HTTP/image.jpg"
    cfg '{"osd":{"enabled":false}}'
    sleep 8
    curl -s -m 60 -u root:12345 -o "$WORK/osd_off.jpg" "http://127.0.0.1:$HTTP/image.jpg"
    [ -n "$rects" ] || { echo "    (/api/v1/osd reports no main-stream overlay)"; return 1; }
    while read -r x y w h; do
        n=$((n + 1))
        if r=$(rect_shown "$WORK/osd_on.jpg" "$WORK/osd_off.jpg" "$x" "$y" "$w" "$h"); then
            ok=$((ok + 1))
        else
            echo "    (rect $x,$y ${w}x$h: $r)"
        fi
    done <<< "$rects"
    [ "$n" -ge 2 ] && [ "$ok" = "$n" ] ||
        { echo "    ($ok of $n rectangles shown; rects: $(echo $rects))"; return 1; }
}

# --- the AV100's way in (NONET): a root shell on UART 2 -------------------
# gsh CMD: run CMD in the guest's shell, print its output (stdout and
# stderr) and return its status. The shell's own echo is dropped by markers
# the echoed command line cannot contain. GSH_TIMEOUT (seconds, 300) bounds
# the command and the transfer of its output each: QEMU's socket takes the
# connection whether or not a shell is listening on the UART.
gsh() {
    python3 - "$QMPDIR/gsh.sock" "$1" "${GSH_TIMEOUT:-300}" <<'PY'
import base64, re, socket, sys, time
path, cmd, limit = sys.argv[1], sys.argv[2], int(sys.argv[3])
# QEMU's chardev takes one client at a time; the last may still be leaving
for attempt in range(30):
    s = socket.socket(socket.AF_UNIX)
    s.settimeout(5)
    try:
        s.connect(path)
        break
    except OSError:
        s.close()
        time.sleep(1)
else:
    sys.exit('gsh: cannot connect to %s' % path)
buf = b''
def until(pat, secs):
    global buf
    end = time.time() + secs
    while time.time() < end:
        m = re.search(pat, buf)
        if m:
            return m
        try:
            d = s.recv(65536)
        except socket.timeout:
            continue
        if not d:
            sys.exit('gsh: the shell went away during %r' % cmd)
        buf += d
    sys.exit('gsh: no answer to %r' % cmd)
# The UART has no flow control: a long line sent at once loses bytes in its
# receive FIFO, and the shell then waits inside a quote. Pace it, and clear
# whatever a previous call left with ^C first.
def send(b):
    for i in range(0, len(b), 16):
        s.sendall(b[i:i + 16])
        time.sleep(0.02)
send(b'\x03\n')
time.sleep(0.5)
send(b'stty -echo 2>/dev/null; ( %s ) > /tmp/gsh.out 2>&1; '
     b'printf "%%s:%%s\\n" __GSH_D""ONE $?\n' % cmd.encode())
rc = int(until(rb'__GSH_DONE:(\d+)', limit).group(1))
buf = b''
send(b'printf "\\n%s\\n" __GSH_B""EGIN; base64 /tmp/gsh.out; '
     b'printf "%s\\n" __GSH_E""ND\n')
until(rb'__GSH_BEGIN\r?\n(?s:.*)__GSH_END', limit)
body = buf.split(b'__GSH_BEGIN', 1)[1].split(b'__GSH_END', 1)[0]
lines = [l.strip() for l in body.split(b'\n')]
data = b''.join(l for l in lines if re.fullmatch(rb'[A-Za-z0-9+/=]{1,76}', l))
sys.stdout.buffer.write(base64.b64decode(data))
sys.exit(rc)
PY
}
# gfetch PATH OUT: a file from the guest
gfetch() { gsh "cat $1" > "$2"; }
# web PATH OUT [JSON]: majestic's HTTP, from inside the guest; a POST of
# JSON when JSON is given (passed through base64, so no quoting survives)
web() {
    if [ -n "${3:-}" ]; then
        gsh "echo $(printf %s "$3" | base64 -w0) | base64 -d > /tmp/gsh.in; curl -s -m 60 -u root:12345 -X POST -H 'Content-Type: application/json' --data-binary @/tmp/gsh.in -o /tmp/gsh.bin http://127.0.0.1$1" >/dev/null
    else
        gsh "curl -s -m 120 -u root:12345 -o /tmp/gsh.bin http://127.0.0.1$1" >/dev/null
    fi || return 1
    gfetch /tmp/gsh.bin "$2"
}
# the shell comes up with init, after the boot's login prompt: ten seconds a
# try, up to the boot's deadline
gweb_ready() {
    while :; do
        GSH_TIMEOUT=10 gsh 'true' >/dev/null 2>&1 && return 0
        [ $SECONDS -lt $DEADLINE ] || break
        sleep 2
    done
    echo "    (no shell on UART 2 by the deadline)"
    return 1
}
# the main stream, as majestic's fragmented MP4: eight seconds of it decode
# to at least 50 pictures and say nothing at error level
g_main_decodes() {
    local n
    gsh 'curl -s -m 8 -u root:12345 -o /tmp/gsh.bin http://127.0.0.1/video.mp4; true' >/dev/null &&
        gfetch /tmp/gsh.bin "$WORK/main.mp4" || return 1
    n=$(ffprobe -v error -count_frames -select_streams v -show_entries \
        stream=nb_read_frames -of csv=p=0 "$WORK/main.mp4" 2>/dev/null | head -1)
    [ "${n:-0}" -ge 50 ] || { echo "    (${n:-no} pictures in eight seconds)"; return 1; }
}
# g_frame OUT: a picture of the main stream (the last of four seconds of
# majestic's fragmented MP4), as a JPEG for rect_shown
g_frame() {
    gsh 'curl -s -m 4 -u root:12345 -o /tmp/gsh.bin http://127.0.0.1/video.mp4; true' >/dev/null &&
        gfetch /tmp/gsh.bin "$WORK/frame.mp4" || return 1
    # the last half second may hold no picture (a busy guest: S97qrscan
    # decodes snapshots for a minute after boot), and ffmpeg then writes
    # nothing and still exits 0: the first picture is as good
    rm -f "$1"
    ffmpeg -nostdin -v error -y -sseof -0.5 -i "$WORK/frame.mp4" -frames:v 1 -q:v 2 "$1" 2>/dev/null
    [ -s "$1" ] || ffmpeg -nostdin -v error -y -i "$WORK/frame.mp4" -frames:v 1 -q:v 2 "$1"
    [ -s "$1" ] || { echo "    (no picture in four seconds of /video.mp4)"; return 1; }
}
g_snapshot() {
    local got
    web /image.jpg "$WORK/snap.jpg" || return 1
    got=$(file "$WORK/snap.jpg" | grep -o 'JPEG image data.*' |
        grep -oE '[0-9]+x[0-9]+' | tail -1)
    [ "$got" = 2560x1440 ] || { echo "    (/image.jpg: ${got:-not a JPEG})"; return 1; }
}
# The second stream turned on (OpenIPC/majestic#525): the oQo ICF001's
# reserved memory (35 MiB) holds the main stream's encoder, the sub stream's
# and the JPEG encoder's only with the sub at 640x360 and the JPEG's stream
# buffer sized for a picture -- the kernel's encoder makes it 256 bytes a kbps
# of the target bitrate it is opened with, and at the main stream's 6720 kbps
# (1.7 MB), or with the sub at 800x448, the third encoder does not fit, on
# the camera as here
g_venc3() {         # the kernel's encoder has main, sub and JPEG open
    gsh 'cat /proc/venc/stat' > "$WORK/venc.stat" || return 1
    grep -qE '^[0-9]+ +640 +360 .* H264 ' "$WORK/venc.stat" &&
        grep -qE '^[0-9]+ +2560 +1440 .* MJPEG ' "$WORK/venc.stat" &&
        grep -E '^[0-9]+ +2560 +1440 ' "$WORK/venc.stat" | grep -qv ' MJPEG ' ||
        { echo "    (/proc/venc/stat: $(grep -E '^[0-9]+ ' "$WORK/venc.stat" | awk '{print $2"x"$3, $6}' | tr '\n' ' '))"; return 1; }
}
# majestic's own processes, zombies included: a process whose threads are
# stuck in the kernel stays a zombie, which start-stop-daemon no longer sees
g_majestic_gone() {
    gsh '! cat /proc/[0-9]*/comm 2>/dev/null | grep -qx majestic' >/dev/null
}
# a restart of majestic, as its init script does it: stop, until it has
# ended, then start in a session of its own (gsh sends ^C before each
# command, which would end a supervisor started in the shell's own group)
g_restart() {
    local from t
    from=$(wc -l < "$CON")
    GSH_TIMEOUT=60 gsh '/etc/init.d/S95majestic stop' > "$WORK/stop.out" ||
        { echo "    (S95majestic stop: $(tr '\n' ' ' < "$WORK/stop.out"))"; return 1; }
    for t in $(seq 10); do
        g_majestic_gone && break
        sleep 2
    done
    g_majestic_gone ||
        { echo "    (stopped, and majestic is still there: $(gsh 'for d in /proc/[0-9]*; do grep -qx majestic $d/comm 2>/dev/null && echo ${d#/proc/} $(grep State $d/status) $(cat $d/wchan); done' | tr '\n' ' '))"; return 1; }
    gsh 'setsid /etc/init.d/S95majestic start </dev/null >/dev/null 2>&1' >/dev/null ||
        return 1
    for t in $(seq 120); do
        tail -n +"$from" "$CON" | grep -aq -E 'anyka: (video0: )?first frame' && break
        sleep 1
    done
    tail -n +"$from" "$CON" | grep -aq -E 'anyka: (video0: )?first frame' ||
        { echo "    (the new majestic got no first frame)"; return 1; }
    sleep 10
}
g_snapshot_sub() {
    local from
    web /api/v1/config "$WORK/cfg.out" '{"video1":{"enabled":true}}' || return 1
    sleep 25                        # the pipeline is rebuilt in place
    g_venc3 || return 1
    g_snapshot || return 1
    echo "    (/image.jpg: $(wc -c < "$WORK/snap.jpg") bytes)"
    # majestic restarted with it saved: the three encoders opened in one go
    # at its start, in a kernel that has had them open before
    from=$(wc -l < "$CON")
    g_restart || return 1
    g_venc3 || return 1
    g_snapshot || return 1
    ! tail -n +"$from" "$CON" | grep -q -E 'snapshots stay off|ion_alloc fail' ||
        { echo "    (restarted: $(tail -n +"$from" "$CON" | grep -m1 -E 'ion_alloc fail|snapshots stay off'))"; return 1; }
    # and as the camera starts with it saved: a power cycle (QMP
    # system_reset, the flash kept)
    from=$(wc -l < "$CON")
    gsh 'sync' >/dev/null || return 1
    qmp_exec system_reset || return 1
    DEADLINE=$((SECONDS + 240))
    local t
    for t in $(seq 240); do
        tail -n +"$from" "$CON" | grep -aq -E 'anyka: (video0: )?first frame' && break
        sleep 1
    done
    sleep 15
    gweb_ready || return 1
    g_venc3 || return 1
    g_snapshot || return 1
    ! tail -n +"$from" "$CON" | grep -q -E 'snapshots stay off|ion_alloc fail' ||
        { echo "    (restarted: $(tail -n +"$from" "$CON" | grep -m1 -E 'ion_alloc fail|snapshots stay off'))"; return 1; }
}
# The oQo ICF001's Wi-Fi, set up as on the camera.  The first boot's
# customizer has set wlandev, S40network has raised GPIO 98 and loaded
# 8733bu, and the dongle enumerated after the rail came up; the network is
# then given with fw_setenv, as the WebUI and the QR onboarding do, and
# wlan0 brought up again with it.
g_wifi_join() {
    gsh 'fw_printenv -n wlandev; cat /sys/class/gpio/gpio98/value; dmesg | grep -c "idVendor=0bda, idProduct=b733"; ls /sys/class/net' > "$WORK/wifi.out" || return 1
    [ "$(sed -n 1p "$WORK/wifi.out")" = rtl8733bu-oqo-icf001 ] &&
        [ "$(sed -n 2p "$WORK/wifi.out")" = 1 ] &&
        [ "$(sed -n 3p "$WORK/wifi.out")" = 1 ] &&
        grep -qx wlan0 "$WORK/wifi.out" ||
        { echo "    (wlandev, GPIO 98, the dongle's enumerations, the interfaces: $(tr '\n' ' ' < "$WORK/wifi.out"))"; return 1; }
    GSH_TIMEOUT=60 gsh "fw_setenv wlanssid OpenIPC && fw_setenv wlanpass $WIFI_PSK && ifdown -f wlan0; ifup -f wlan0" > "$WORK/ifup.out" 2>&1 || true
    g_wifi_up 60
}
# g_wifi_up SECONDS: wlan0 associated (iwgetid) and with a lease, in time
g_wifi_up() {         # g_wifi_up SECONDS: a deadline, each probe within it
    local got= end=$((SECONDS + $1))
    while [ $SECONDS -lt $end ]; do
        got=$(GSH_TIMEOUT=$((end - SECONDS + 5)) gsh 'ip -4 addr show wlan0 | grep -o "inet [0-9.]*"; iwgetid -r wlan0' | tr '\n' ' ')
        case $got in "inet 10.0.2."*" OpenIPC ") return 0 ;; esac
        sleep 1
    done
    echo "    (wlan0: '$got')"
    return 1
}
# S97qrscan (wlandev set) reads /image.jpg for QR codes for about a minute
# after boot, holding a 2560x1440 picture (3.7 MB): with the radio's share
# of memory gone, majestic's live backlog is squeezed meanwhile ("Live
# backlog under pressure", frames held back from /video.mp4), as on the
# camera. The window's end, with no OOM in it (OpenIPC/majestic#525: the
# camera's kernel killed qrscan there with the sub stream on).
g_qrscan_done() {
    local t
    for t in $(seq 300); do
        gsh 'ps | grep -v grep | grep -q qrscan.sh' >/dev/null || break
        sleep 1
    done
    gsh "logread | grep -o 'qrscan: .*' | tail -1; dmesg | grep -i -E 'out of memory|oom-kill' | tail -2" > "$WORK/qr.out" || return 1
    sed 's/^/    (/; s/$/)/' "$WORK/qr.out"
    ! grep -qi -E 'out of memory|oom-kill' "$WORK/qr.out" &&
        gsh 'ps | grep -v grep | grep -q qrscan.sh && echo running || echo gone' |
        grep -qx gone
}
# after the power cycle with the sub stream saved: the camera's boot, Wi-Fi
# joined from the saved network, majestic's three encoders, the QR scan's
# window over; the memory that leaves
g_wifi_memory() {
    g_wifi_up 120 || return 1
    g_qrscan_done || return 1
    gsh "awk '/MemTotal|MemFree|MemAvailable/{printf \"%s %s kB  \", \$1, \$2}' /proc/meminfo; echo; dmesg | grep -i -E 'oom-kill|Killed process' | tail -3" > "$WORK/mem.out" || return 1
    sed 's/^/    (/; s/ *$/)/' "$WORK/mem.out"
}
# Day and night from the ISP's exposure (OpenIPC/majestic#420) on the AV100:
# majestic reads its vendor AE state from /proc/umap/isp0, where a digital
# gain above 1x says there is no light left. ggauge NAME [PATH]: a value off
# /metrics (or /metrics/night), through the guest
ggauge() {
    web "${2:-/metrics}" "$WORK/metrics.txt" >/dev/null 2>&1 || return 0
    sed -n "s/^$1 \([-0-9.]*\)\$/\1/p" "$WORK/metrics.txt" | head -1
}
g_reports_exposure() {
    local got= end=$((SECONDS + 60))
    while [ $SECONDS -lt $end ]; do
        got=$(ggauge isp_again)
        [ -n "$got" ] && return 0
        sleep 2
    done
    echo "    (/metrics has no isp_again)"
    return 1
}
# the vendor AE's own reading: AvgLumi, the first value under its heading
g_avglumi() {
    gsh 'cat /proc/umap/isp0' > "$WORK/umap.txt" || return 1
    awk '/^ *AvgLumi/ { getline; print $1; exit }' "$WORK/umap.txt"
}
g_umap_ae() {       # the AE line, for the logs
    awk '/^ *AvgLumi/ { h = $0; getline; print h; print; exit }' "$WORK/umap.txt" |
        tr -s ' ' | sed 's/^/    (/; s/$/)/'
}
g_night_becomes() {     # g_night_becomes 0|1 SECONDS
    local got= end=$((SECONDS + $2))
    while [ $SECONDS -lt $end ]; do
        got=$(ggauge night_enabled /metrics/night)
        [ "$got" = "$1" ] && return 0
        sleep 2
    done
    echo "    (night_enabled ${got:-absent} after $2 s; isp_again $(ggauge isp_again))"
    g_avglumi >/dev/null && g_umap_ae
    return 1
}
LUMI_DAY=
g_day_lit() {           # day under the default light, and AE sees the scene
    g_night_becomes 0 90 || return 1
    sleep 10            # past AE's first steps
    LUMI_DAY=$(g_avglumi) || return 1
    g_umap_ae
    [ "${LUMI_DAY:-0}" -gt 0 ] ||
        { echo "    (AvgLumi ${LUMI_DAY:-absent} in a lit scene)"; return 1; }
}
g_covered() {
    local l
    qom_set /machine/isp light 1 && g_night_becomes 1 150 || return 1
    l=$(g_avglumi) || return 1
    g_umap_ae
    case $l in ''|*[!0-9]*) echo "    (no AvgLumi reading covered)"; return 1 ;; esac
    [ "$l" -lt "${LUMI_DAY:-0}" ] ||
        { echo "    (AvgLumi ${l:-absent} covered, ${LUMI_DAY:-absent} lit)"; return 1; }
}
g_uncovered() {
    local l
    qom_set /machine/isp light 100 && g_night_becomes 0 150 || return 1
    sleep 10
    l=$(g_avglumi) || return 1
    g_umap_ae
    [ "${l:-0}" -gt 0 ] || { echo "    (AvgLumi ${l:-absent} lit again)"; return 1; }
}
# Audio on the AV100's codec: majestic opens the microphone and the speaker
# at the camera's default rate, the ADC hears the twin's 1 kHz, and what
# /play_audio is given reaches the DAC
mic_rate() { grep -a 'anyka: microphone at' "$CON" | tail -1 | sed -n 's/.*microphone at \([0-9]*\) Hz.*/\1/p'; }
spk_rate() { grep -a 'anyka: speaker at' "$CON" | tail -1 | sed -n 's/.*speaker at \([0-9]*\) Hz.*/\1/p'; }
g_audio_open() {
    [ -n "$(mic_rate)" ] && [ -n "$(spk_rate)" ] &&
        ! grep -aq -E 'microphone did not|speaker did not|no microphone|no speaker' "$CON" ||
        { echo "    ($(grep -a -E 'anyka: (the )?(microphone|speaker|no microphone|no speaker)' "$CON" | tail -4 | sed 's/.*majestic\[[0-9]*\]: //' | tr '\n' ';'))"; return 1; }
}
g_mic_tone() {
    local hz rate
    rate=$(mic_rate)
    gsh 'curl -s -m 3 -u root:12345 -o /tmp/gsh.bin http://127.0.0.1/audio.pcm; true' >/dev/null &&
        gfetch /tmp/gsh.bin "$WORK/mic.raw" || return 1
    hz=$(tone_hz "$WORK/mic.raw" 1 "${rate:-48000}")
    near "$hz" 1000 ||
        { echo "    (/audio.pcm at ${rate:-?} Hz, $(wc -c < "$WORK/mic.raw") bytes: ${hz:-no} Hz, not 1000)"; return 1; }
}
g_speaker_tone() {
    local hz rate
    rate=$(spk_rate)
    : > "$WORK/dac.raw"
    GSH_TIMEOUT=60 gsh "curl -s -m 30 -u root:12345 --data-binary @/root/tone440.pcm -H 'Content-Type: audio/L16;rate=8000;channels=1' http://127.0.0.1/play_audio" >/dev/null ||
        return 1
    sleep 4
    hz=$(tone_hz "$WORK/dac.raw" 2 "${rate:-48000}")
    near "$hz" 440 ||
        { echo "    (the DAC at ${rate:-?} Hz played $(wc -c < "$WORK/dac.raw") bytes, ${hz:-nothing} Hz, not 440)"; return 1; }
}
# Busy scenes (OpenIPC/majestic#525): the JPEG encoder's stream buffer is
# now the kernel's smallest, and a detailed picture must still come back
# whole. A textured scene (about 480 KB at 2560x1440) is a whole JPEG; noise
# over the whole frame, which no JPEG of the core's own buffer (w*h/4)
# holds at any quality, may be refused, but is never a picture cut short --
# the core returns one without its end and no error -- and afterwards the
# quality is what it was
busy_make() {       # busy_make OUT AMPLITUDE: a ramp with noise on it
    python3 - "$1" "$2" <<'PY2'
import random, sys
W, H, A = 2560, 1440, int(sys.argv[2])
random.seed(1)
noise = bytes(random.randrange(256) for _ in range(65536))
ramp = [x * 200 // W + 28 for x in range(W)]
with open(sys.argv[1], 'wb') as f:
    f.write(b'YUV4MPEG2 W%d H%d F25:1 Ip A1:1 C420jpeg\n' % (W, H))
    f.write(b'FRAME\n')
    f.write(bytes(max(16, min(235, ramp[i % W] + (noise[(i * 7) & 0xFFFF] * A >> 8) - A // 2))
                  for i in range(W * H)))
    f.write(bytes([128]) * (W * H // 2))
PY2
}
jpeg_whole() {      # jpeg_whole FILE: a JPEG from SOI to EOI that decodes
    python3 -c "import sys; d = open(sys.argv[1], 'rb').read(); sys.exit(d[:2] != b'\xff\xd8' or d[-2:] != b'\xff\xd9')" "$1" &&
        [ -z "$(ffmpeg -nostdin -v error -i "$1" -f null - 2>&1)" ]
}
g_snapshot_busy() {
    local rc=0 before after
    g_snapshot || return 1
    before=$(wc -c < "$WORK/snap.jpg")
    busy_make "$WORK/busy.y4m" 64 || return 1
    qom_set_str /machine/isp play "$WORK/busy.y4m" || return 1
    sleep 8
    web /image.jpg "$WORK/busy.jpg" || rc=1
    echo "    (textured scene: /image.jpg $(wc -c < "$WORK/busy.jpg" 2>/dev/null) bytes)"
    jpeg_whole "$WORK/busy.jpg" || { echo "    (it is not a whole JPEG)"; rc=1; }
    busy_make "$WORK/noise.y4m" 512 || return 1
    qom_set_str /machine/isp play "$WORK/noise.y4m" || return 1
    sleep 8
    web /image.jpg "$WORK/noise.jpg" || rc=1
    if [ "$(head -c 2 "$WORK/noise.jpg" | od -An -tx1 | tr -d ' ')" = ffd8 ]; then
        echo "    (noise: /image.jpg $(wc -c < "$WORK/noise.jpg") bytes)"
        jpeg_whole "$WORK/noise.jpg" || { echo "    (noise: a JPEG cut short)"; rc=1; }
    else
        echo "    (noise: refused, $(head -c 160 "$WORK/noise.jpg" | sed 's/<[^>]*>/ /g'))"
    fi
    qom_set_str /machine/isp play "" || rc=1
    sleep 8
    # and the quality comes back, a step a snapshot (av_jpeg_recover): within
    # ten snapshots of the test pattern its JPEG is as large as before
    local n
    for n in $(seq 10); do
        g_snapshot || return 1
        after=$(wc -c < "$WORK/snap.jpg")
        [ $((after * 5)) -ge $((before * 4)) ] && [ $((after * 4)) -le $((before * 5)) ] && break
    done
    echo "    (the test pattern: $before bytes before, $after after $n snapshot(s))"
    [ $((after * 5)) -ge $((before * 4)) ] && [ $((after * 4)) -le $((before * 5)) ] ||
        { echo "    (the quality did not come back)"; rc=1; }
    return $rc
}
# the overlay over the guest's HTTP, as osd_shown() below, but judged on the
# main stream's pictures: /image.jpg is that picture, and on the AV100 its
# JPEG channel does not open yet (docs/anyka.md, the AV100 encoder)
g_osd_shown() {
    local rects n=0 r x y w h ok=0
    web /api/v1/config "$WORK/cfg.out" '{"osd":{"enabled":true,"template":"TWIN OSD %H:%M:%S","anchor":"top-left","bgAlpha":100,"overlays":{"1":{"template":"SECOND 0123456789","anchor":"bottom-right","bgAlpha":100}}}}'
    sleep 8
    web /api/v1/osd "$WORK/osd.json"
    rects=$(jq -r '.overlays[] | select(.chn == 0 and (.mark | not)) | .rect | map(tostring) | join(" ")' "$WORK/osd.json" 2>/dev/null)
    g_frame "$WORK/osd_on.jpg" || return 1
    web /api/v1/config "$WORK/cfg.out" '{"osd":{"enabled":false}}'
    sleep 8
    g_frame "$WORK/osd_off.jpg" || return 1
    [ -n "$rects" ] || { echo "    (/api/v1/osd: $(head -c 300 "$WORK/osd.json"))"; return 1; }
    while read -r x y w h; do
        n=$((n + 1))
        if r=$(rect_shown "$WORK/osd_on.jpg" "$WORK/osd_off.jpg" "$x" "$y" "$w" "$h"); then
            ok=$((ok + 1))
        else
            echo "    (rect $x,$y ${w}x$h: $r)"
        fi
    done <<< "$rects"
    [ "$n" -ge 2 ] && [ "$ok" = "$n" ] ||
        { echo "    ($ok of $n rectangles shown; rects: $(echo $rects))"; return 1; }
}

echo "$SOC: $NAME"
check 'boots to the login prompt' waitfor 'login:'
[ $fail = 0 ] && check 'majestic gets the first frame' waitfor 'anyka: (video0: )?first frame'
check 'majestic starts its SDK and the encoder answers' no_sdk_error
if [ $fail = 0 ] && [ -n "${NONET:-}" ]; then
    check 'the shell on UART 2 answers' gweb_ready
    check 'Wi-Fi: the rail up, the RTL8733BU enumerated; fw_setenv, and wlan0 joins with a lease' g_wifi_join
    check "S97qrscan's scan window after boot ends, with no OOM" g_qrscan_done
    check 'main stream decodes (fragmented MP4, 50 pictures)' g_main_decodes
    check '/image.jpg is a 2560x1440 JPEG' g_snapshot
    check 'the overlay: two lines on their plates in the picture, gone when off' g_osd_shown
    check 'the second stream on: it streams, and /image.jpg is still 2560x1440 (#525)' g_snapshot_sub
    check 'Wi-Fi joined again at boot; the memory left (#525)' g_wifi_memory
    check 'busy scenes: whole JPEGs, and never one cut short' g_snapshot_busy
    check 'the ISP reports its exposure (isp_again on /metrics)' g_reports_exposure
    check 'day under the default light, and AE sees the scene (AvgLumi)' g_day_lit
    check 'the lens covered (light 1): night, AvgLumi down' g_covered
    check 'lit again (light 100): day' g_uncovered
    check 'the light monitor never gave up' monitor_kept
    check 'audio: majestic opens the microphone and the speaker' g_audio_open
    check 'the microphone: /audio.pcm carries the 1 kHz the ADC hears' g_mic_tone
    check 'the speaker: /play_audio reaches the DAC at 440 Hz' g_speaker_tone
    check 'still no SDK or encoder error' no_sdk_error
elif [ $fail = 0 ]; then
    check "the schema offers the encoder's codecs ($OFFERED)" codecs_offered
    check "main stream is $PROBED" main_codec
    check 'main stream decodes (50 pictures)' decodes stream=0
    check 'second stream decodes (50 pictures)' decodes stream=1
    check "second stream's automatic size is $SUB_AUTO" sub_auto
    check '/image.jpg is a JPEG of the main stream' snapshot
    case $SOC in
    ev300|ev330)
        check 'P pictures as clean as I pictures, in a scene that moves fast (#521)' p_clean ;;
    esac
    check 'the ISP reports its exposure (isp_again on /metrics)' reports_exposure
    check 'day under the default light' night_becomes 0 60
    check 'the lens covered (light 1): night' covered
    check 'lit again (light 100): day' uncovered
    check 'the light monitor never gave up' monitor_kept
    check 'no battery until one is set: /api/v1/battery is 404' no_battery
    if [ "$SOC" = ev300 ]; then
        check 'battery.* saved' battery_set
        check 'AIN0 1450 mV: 50%, not charging' battery_at 1450 50 false
        check 'AIN0 1250 mV: empty' battery_at 1250 0 false
        check 'AIN0 1700 mV: charging, charge unknown' battery_at 1700 null true
    fi
    if [ "$SOC" = ev330 ]; then
        # The generic EV330 tree enables the codec, and its kernel panics at
        # the first capture: the clock driver sets the core PLL to the
        # device tree's 640 MHz with OD 0 (0x018203A0 at SYSCTRL + 8), which
        # ak39_codec_get_asic_pll_clk() refuses ("asic pll clk: 640(Mhz) is
        # unusable"). Not the twin's: that is what the kernel writes.
        echo "  SKIP: audio (the EV330 kernel panics in its codec driver)"
    else
    check 'audio.enabled: majestic answers for the microphone' audio_on
    fi
    if [ "$SOC" = ev330 ]; then
        :
    elif [ "$SOC" = ev200 ]; then
        check 'the microphone: the stream carries the 1 kHz the ADC hears' mic_tone
        check 'the speaker: /play_audio reaches the DAC at 440 Hz' speaker_tone
        check 'audio.volume live: 25 is 10 dB under 50 (codec), 75 6 dB over (software)' mic_gain
        check 'audio.volume 100: the software boost leaves the DC offset out' boost_no_dc
        check "the ADC's DC offset is there without audio.vqe" adc_dc_raw
        check 'audio.vqe high-pass: the offset goes, the tone stays' vqe_hpf
        check 'audio.vqe AGC: a quiet microphone comes up 15-20 dB' vqe_agc
    else
        # the PE3020-W's device tree disables the codec: the card refuses
        check 'no codec on this board: audio refused, video goes on' audio_refused
        check 'and the main stream still decodes' decodes stream=0
        check 'audio.volume saved live: no rebuild for a codec that is not there' volume_no_rebuild
    fi
    check '/night/on: the picture goes grey' night_grey
    check '/night/off: the colour comes back' day_colour
    check 'and both streams still decode' decodes stream=0
    check '...the second too' decodes stream=1
    check 'image.mirror stays through a night and back' mirror_at_night
    [ "$SOC" = ev200 ] && check "/api/v1/pinmux: the 79 pads of ipctool's EV200 table" pins_mapped
    if [ "$SOC" = ev200 ]; then
        if [ -n "$IR_IN" ]; then
            check "IR-cut: the kernel leaves GPIO $IR_OUT / $IR_IN to majestic" ircut_pads_free
            check "IR-cut: the pin search pulse $IR_OUT,$IR_IN swings the filter out, and the picture shows it" ircut_search_hit
            check "IR-cut: irCutPin1 $IR_OUT / irCutPin2 $IR_IN move it on /night/on and /night/off" ircut_night
        else
            # the WebUI's search pulses pairs and reads the picture after
            # the pulse: a spring-return filter is back in by then
            check "IR-cut: the kernel leaves GPIO $IR_OUT to majestic" ircut_pads_free
            check "IR-cut: irCutPin1 $IR_OUT alone holds the filter out at night, and lets it back by day" ircut_night
        fi
    fi
    check 'image.saturation and luminance live on the YUV effect' picture_live
    check 'isp.exposure / aGain / ispGain cap the AE, and cleared give it back' ae_capped
    check 'isp.awbMode manual, isp.awbGains 3,1: the picture turns red' wb_manual
    if [ "$SOC" = ev200 ] && can_turn; then
        check 'image.rotate 90: 720x1280, 360x640 and a 720x1280 snapshot, and 0 turns them back' turned
        check 'image.luminance stays through a pipeline rebuild' kept_over_rebuild
        check 'and back: the main stream decodes' decodes stream=0
    elif [ "$SOC" = ev200 ]; then
        echo "  (image.rotate not offered: this kernel's ak-venc has no V4L2_CID_ROTATE)"
    fi
    check 'SDR: the stream carries no HLG label' sdr_labelled
    check 'isp.hdr hlg: the stream says BT.709 / ARIB STD-B67' hlg_labelled
    if grep -aq 'OSD colour table: Not a tty' "$CON"; then
        # the open kernel's /dev/isp_char before OpenIPC/linux#848
        echo "  (the overlay not checked: this image's kernel has no ISP OSD ioctls)"
    else
        check 'the overlay: two lines on their plates in the picture, gone when off' osd_shown
    fi
    check 'still no SDK or encoder error' no_sdk_error
fi
if [ $fail != 0 ]; then
    echo "--- console (last 60 lines)"
    tail -n 60 "$CON"
fi
[ -n "$KEEP" ] || [ $fail != 0 ] || rm -rf "$WORK/pkg" "$WORK/root.sq" "$WORK/nor.bin"
exit $fail
