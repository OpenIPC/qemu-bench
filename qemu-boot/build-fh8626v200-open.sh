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
# the Wi-Fi driver / tools the image carries.
#
#   build-fh8626v200-open.sh [--dir DIR] [--commit SHA] [--jobs N]
#
# Prints the path of flash_image.bin; boot it with
# qemu-boot/test-fh8626v200-boot.sh --flash <it>.
set -euo pipefail

REPO=https://github.com/peterheinrich-zhaw/cleanFirmwarePoC.git
COMMIT=bb25ea6ba032c59373a339274b30a2677cb82207
DIR=
JOBS=$(nproc)

while [ $# -gt 0 ]; do
    case "$1" in
    --dir) DIR=$2; shift 2 ;;
    --commit) COMMIT=$2; shift 2 ;;
    --jobs) JOBS=$2; shift 2 ;;
    -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
    esac
done
[ -n "$DIR" ] || DIR=$(mktemp -d -t fh8626v200-open.XXXXXX)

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

if [ ! -d "$DIR/src/.git" ]; then
    git clone -q "$REPO" "$DIR/src"
fi
git -C "$DIR/src" fetch -q origin "$COMMIT" 2>/dev/null || true
git -C "$DIR/src" checkout -q "$COMMIT"

cd "$DIR/src"
make fetch
[ -d work/linux/.git ] || make prepare
# the loader's Makefile takes CROSS, U-Boot's CROSS_COMPILE
make -j1 CROSS="$CROSS" CROSS_COMPILE="$CROSS" JOBS="$JOBS"
echo "$DIR/src/flash_image.bin"
