#!/bin/bash
#
# Boot the Motorola VIP1003G (STi7105 / ST40 SH4) machine in qemu-bench.
#
# Modes (default: console):
#   --console    Serial console only (-nographic), no graphics window.
#   --graphics   QEMU graphics window + serial console on stdio.
#
# Examples:
#   bash qemu-boot/run-vip1003g.sh --console -kernel vmlinux -initrd initramfs.cpio.gz
#   bash qemu-boot/run-vip1003g.sh --graphics -kernel vmlinux -initrd initramfs.cpio.gz
#
# Extra arguments are passed through to QEMU.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(dirname "$SCRIPT_DIR")"
# ST40 VIP1003G binaries from the ST toolchain are SH4 little-endian.
QEMU_BIN="${QEMU_BIN:-$REPO_ROOT/qemu-src/build/qemu-system-sh4}"
MACHINE="vip1003g"
RAM="${RAM:-256M}"
MODE="console"

PASS_ARGS=()
for a in "$@"; do
    case "$a" in
        --console) MODE="console" ;;
        --graphics|--display) MODE="graphics" ;;
        --help|-h)
            sed -n '1,20p' "$0"
            exit 0
            ;;
        *) PASS_ARGS+=("$a") ;;
    esac
done

if [ ! -x "$QEMU_BIN" ]; then
    echo "qemu-system-sh4 not found at $QEMU_BIN" >&2
    echo "Build it with: bash qemu/setup.sh" >&2
    exit 1
fi

have_append=0
have_serial=0
for a in "${PASS_ARGS[@]:-}"; do
    case "$a" in
        -append|-append=*) have_append=1 ;;
        -serial) have_serial=1 ;;
    esac
done

ARGS=(-M "$MACHINE" -m "$RAM")

if [ "$MODE" = "graphics" ]; then
    # Graphics window + serial console on stdio.
    if [ "$have_serial" -eq 0 ]; then
        ARGS+=(-serial stdio)
    fi
    # Keep default SDL/GTK display (do not force -nographic).
    ARGS+=(-display "${DISPLAY_BACKEND:-default}")
else
    # Console-only mode.
    ARGS+=(-nographic)
    if [ "$have_serial" -eq 0 ]; then
        ARGS+=(-serial mon:stdio)
    fi
fi

if [ "$have_append" -eq 0 ]; then
    ARGS+=(-append "console=ttyAS0,115200 earlyprintk loglevel=8")
fi

LOGDIR="${LOGDIR:-$HOME/vip1003g_work/tmp}"
mkdir -p "$LOGDIR"
ARGS+=(-d guest_errors,unimp -D "$LOGDIR/qemu-vip1003g-unimp.log")

echo "Mode: $MODE" >&2
echo "Running: $QEMU_BIN ${ARGS[*]} ${PASS_ARGS[*]:-}" >&2
exec "$QEMU_BIN" "${ARGS[@]}" "${PASS_ARGS[@]:-}"
