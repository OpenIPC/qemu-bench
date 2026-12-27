#!/bin/bash
#
# Boot a Molchip DVR or NVR's whole-flash dump on an emulated Molchip SoC
#
#   bash qemu-boot/run-molchip.sh <machine> <flash.bin> [qemu args...]
#
# e.g. run-molchip.sh fy01 dump.bin.  Machines: fy01 (MC6630, MC6830),
# fy10p (MC6850).  Erases and programs are written back to the image,
# so boot a copy of a dump.
#
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(dirname "$SCRIPT_DIR")"
QEMU="$REPO_ROOT/qemu-src/build/qemu-system-arm"

if [ $# -lt 2 ]; then
    sed -n '3,9p' "$0" >&2
    exit 2
fi
MACHINE=$1
FLASH=$2
shift 2

TAP="${TAP:-tap0}"
if ip link show "$TAP" &>/dev/null 2>&1; then
    NIC_ARGS="-nic tap,ifname=$TAP,script=no,downscript=no"
    echo "Using bridged TAP networking ($TAP)"
else
    NIC_ARGS="-nic user"
    echo "TAP not available; using SLIRP user-mode networking"
fi

exec "$QEMU" -M "$MACHINE,flash-file=$FLASH" \
    -nographic -serial mon:stdio \
    $NIC_ARGS \
    "$@"
