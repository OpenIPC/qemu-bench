#!/bin/bash
# Build the open FH8626V200 firmware (peterheinrich-zhaw/cleanFirmwarePoC,
# GPLv3) into the 8 MiB SPI NOR image that `-M fh8626v200` boots:
#
#   0x000000  boot header ("2BL*OABD"), DDR_0 script, 2nd-stage loader
#             (run from SRAM 0x10008000)
#   0x008000  U-Boot 2026.07 (loaded to 0xA0000000)
#   0x080000  Linux 6.18 zImage + appended DTB + BusyBox initramfs
#
# The project pins its Linux / U-Boot / BusyBox tarballs and applies its
# patches; this script only fetches it at a pinned commit and runs its
# Makefile.  Its loader and U-Boot want arm-none-eabi-gcc, which
# arm-linux-gnueabi-gcc stands in for when it is missing (both are
# freestanding builds).  Network access is needed for the tarballs and
# the Wi-Fi driver the image carries.  Its static iw / wpa_supplicant
# (WITH_WIFI_TOOLS) are left out: the twin has no Wi-Fi, and their hosts
# are not always reachable from CI runners.  BusyBox, which the project's
# rootfs script fetches from busybox.net alone, is put in place first,
# from there or from Debian's copy of the same upstream tarball, checked
# against its SHA-256.
#
#   build-fh8626v200-open.sh [--dir DIR] [--commit SHA] [--jobs N] [--out FILE]
#
# Prints the path of flash_image.bin (and copies it to FILE with --out);
# boot it with qemu-boot/test-fh8626v200-boot.sh --flash <it>.
set -euo pipefail

REPO=https://github.com/peterheinrich-zhaw/cleanFirmwarePoC.git
COMMIT=bb25ea6ba032c59373a339274b30a2677cb82207
BB_VER=1.37.0
BB_SHA256=3311dff32e746499f4df0d5df04d7eb396382d7e108bb9250e7b519b837043a4
DIR=
OUT=
JOBS=$(nproc)

while [ $# -gt 0 ]; do
    case "$1" in
    --dir) DIR=$2; shift 2 ;;
    --commit) COMMIT=$2; shift 2 ;;
    --jobs) JOBS=$2; shift 2 ;;
    --out) OUT=$2; shift 2 ;;
    -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
    esac
done
[ -n "$DIR" ] || DIR=$(mktemp -d -t fh8626v200-open.XXXXXX)
# absolute: the build runs from inside the checkout
DIR=$(realpath -m "$DIR")
[ -z "$OUT" ] || OUT=$(realpath -m "$OUT")

if command -v arm-none-eabi-gcc >/dev/null; then
    CROSS=arm-none-eabi-
elif command -v arm-linux-gnueabi-gcc >/dev/null; then
    CROSS=arm-linux-gnueabi-
else
    echo "need arm-none-eabi-gcc or arm-linux-gnueabi-gcc" >&2
    exit 1
fi
command -v arm-linux-gnueabi-gcc >/dev/null || {
    echo "need arm-linux-gnueabi-gcc (soft-float) for the kernel" >&2
    exit 1
}

SRC=$DIR/src
if [ ! -d "$SRC/.git" ]; then
    git clone -q "$REPO" "$SRC"
fi
# a reused checkout builds the pinned revision and nothing else
if [ -n "$(git -C "$SRC" status --porcelain --untracked-files=no)" ]; then
    echo "$SRC has local changes; build in a fresh --dir" >&2
    exit 1
fi
git -C "$SRC" fetch -q origin "$COMMIT" 2>/dev/null || true
git -C "$SRC" checkout -q "$COMMIT"
COMMIT=$(git -C "$SRC" rev-parse HEAD)

# work/ and build/ are generated from the checkout's patches: prepared for
# another revision, they go
cd "$SRC"
STAMP=$SRC/.prepared-for
if [ -d work/linux/.git ] && [ "$(cat "$STAMP" 2>/dev/null)" != "$COMMIT" ]; then
    rm -rf "$SRC/work" "$SRC/build"
fi
make fetch
if [ ! -d work/linux/.git ]; then
    make prepare
    echo "$COMMIT" > "$STAMP"
fi
# BusyBox where rootfs/build_rootfs.sh looks before it downloads
BB=$SRC/build/rootfs
if [ ! -d "$BB/busybox-$BB_VER" ]; then
    mkdir -p "$BB"
    tb=$BB/busybox-$BB_VER.tar.bz2
    for url in "https://busybox.net/downloads/busybox-$BB_VER.tar.bz2" \
               "https://deb.debian.org/debian/pool/main/b/busybox/busybox_$BB_VER.orig.tar.bz2"; do
        rm -f "$tb"
        if curl -fsSL --retry 3 --connect-timeout 20 --max-time 300 -o "$tb" "$url" &&
           echo "$BB_SHA256  $tb" | sha256sum -c --quiet; then
            break
        fi
    done
    echo "$BB_SHA256  $tb" | sha256sum -c --quiet
    tar xf "$tb" -C "$BB"
fi

# the loader's Makefile takes CROSS, U-Boot's CROSS_COMPILE
make -j1 CROSS="$CROSS" CROSS_COMPILE="$CROSS" JOBS="$JOBS" WITH_WIFI_TOOLS=0
if [ -n "$OUT" ]; then
    cp "$SRC/flash_image.bin" "$OUT"
fi
echo "$SRC/flash_image.bin"
