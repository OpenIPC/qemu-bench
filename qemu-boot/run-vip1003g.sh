#!/bin/bash
#
# Boot the Motorola VIP1003G (STi7105 / ST40 SH4) machine in qemu-bench.
#
# Examples:
#   bash qemu-boot/run-vip1003g.sh -kernel vmlinux.bin
#   bash qemu-boot/run-vip1003g.sh -kernel kreatv-kernel-SMARTLABS.bin \
#       -initrd rootfs.cpio.gz
#   bash qemu-boot/run-vip1003g.sh -bios onboard_flash.bin -kernel vmlinux.bin
#
# The script adds a default serial console and appends console=ttyAS0,115200
# unless the user provides -append. Extra arguments are passed to QEMU.
#
# NOTE: This is an MVP bring-up machine. Real VIP1003G/STLinux kernels will
# likely need more device stubs (ILC/timers/clockgen/GMAC/NAND).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(dirname "$SCRIPT_DIR")"
QEMU="$REPO_ROOT/qemu-src/build/qemu-system-sh4eb"
MACHINE="vip1003g"
RAM="${RAM:-256M}"

if [ ! -x "$QEMU" ]; then
    echo "qemu-system-sh4eb not found at $QEMU" >&2
    echo "Build it with: bash qemu/setup.sh" >&2
    exit 1
fi

have_append=0
have_serial=0
for a in "$@"; do
    case "$a" in
        -append|-append=*) have_append=1 ;;
        -serial) have_serial=1 ;;
    esac
done

ARGS=(-M "$MACHINE" -m "$RAM" -nographic)

if [ "$have_serial" -eq 0 ]; then
    ARGS+=(-serial mon:stdio)
fi

if [ "$have_append" -eq 0 ]; then
    # Only meaningful for -kernel boots; harmless otherwise.
    ARGS+=(-append "console=ttyAS0,115200 earlyprintk loglevel=8")
fi

# Optional debug log (kept under workdir by default).
LOGDIR="${LOGDIR:-$HOME/vip1003g_work/tmp}"
mkdir -p "$LOGDIR"
ARGS+=(-d guest_errors,unimp -D "$LOGDIR/qemu-vip1003g-unimp.log")

echo "Running: $QEMU ${ARGS[*]} $*" >&2
exec "$QEMU" "${ARGS[@]}" "$@"
