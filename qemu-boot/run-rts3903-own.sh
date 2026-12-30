#!/usr/bin/env bash
# Boot RTS3903 with an own-built Linux 3.10.27 (RLX4181) kernel + initramfs.
#
# Convenience wrapper for bring-up (no real camera / no flash). Uses the
# qemu-bench rts3903 machine and the local qemu-system-mipsel build.
#
# Usage:
#   ./qemu-boot/run-rts3903-own.sh [options] [-- <extra qemu args...>]
#
# Options:
#   -k PATH   Kernel uImage (default: /home/thedayg0ne/work/linux-3.10.27-rts3903/uImage)
#   -i PATH   Initramfs cpio (default: /home/thedayg0ne/work/rts3903/initramfs-openipc.cpio;
#             use "" or "none" to boot without -initrd)
#   -a STR    Kernel append/cmdline (default: "console=ttyS0,115200 rdinit=/init panic=1")
#   -s SPEC   Serial chardev (default: mon:stdio; e.g. file:/tmp/rts3903.log)
#   -m SIZE   RAM size (default: 64M)
#   -n        Dry-run: print the command and exit
#   -h        Show this help
#
# Environment overrides: QEMU, KERNEL, INITRD, APPEND, SERIAL, MEM
#
# Notes:
#   - RTS3903 bring-up console is ttyS0 at MMIO 0x18810100 (regshift=2), 8250 16550A.
#   - The rts3903 machine currently loads the kernel but does NOT wire -initrd into
#     guest memory. If the kernel lacks a built-in initramfs, either use a kernel
#     with CONFIG_INITRAMFS_SOURCE or extend hw/mips/realtek-rts.c to place the initrd.
#   - Extra args after "--" are passed through to QEMU.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(dirname "$SCRIPT_DIR")"

QEMU="${QEMU:-$REPO_ROOT/qemu-src/build/qemu-system-mipsel}"
KERNEL="${KERNEL:-/home/thedayg0ne/work/linux-3.10.27-rts3903/uImage}"
INITRD="${INITRD-/home/thedayg0ne/work/rts3903/initramfs-openipc.cpio}"
APPEND="${APPEND:-console=ttyS0,115200 rdinit=/init panic=1}"
SERIAL="${SERIAL:-mon:stdio}"
MEM="${MEM:-64M}"
DRY_RUN=0

usage() {
  sed -n '2,/^set -euo pipefail$/p' "$0" | sed '$d; s/^# \{0,1\}//'
}

while getopts ":k:i:a:s:m:nh" opt; do
  case "$opt" in
    k) KERNEL="$OPTARG" ;;
    i) INITRD="$OPTARG" ;;
    a) APPEND="$OPTARG" ;;
    s) SERIAL="$OPTARG" ;;
    m) MEM="$OPTARG" ;;
    n) DRY_RUN=1 ;;
    h) usage; exit 0 ;;
    \?) echo "unknown option: -$OPTARG" >&2; usage >&2; exit 2 ;;
    :) echo "option -$OPTARG requires an argument" >&2; usage >&2; exit 2 ;;
  esac
done
shift $((OPTIND - 1))

EXTRA_QEMU_ARGS=()
if [ "${1:-}" = "--" ]; then
  shift
  EXTRA_QEMU_ARGS=("$@")
elif [ "$#" -gt 0 ]; then
  # Convenience: treat remaining args as extra qemu args.
  EXTRA_QEMU_ARGS=("$@")
fi

if [ ! -x "$QEMU" ]; then
  echo "qemu binary not found/executable: $QEMU" >&2
  exit 1
fi
if [ ! -f "$KERNEL" ]; then
  echo "kernel not found: $KERNEL" >&2
  exit 1
fi

CMD=("$QEMU" -M rts3903 -m "$MEM" -nographic
  -kernel "$KERNEL"
  -append "$APPEND"
  -serial "$SERIAL")

if [ -n "$INITRD" ] && [ "$INITRD" != "none" ]; then
  if [ ! -f "$INITRD" ]; then
    echo "initrd not found: $INITRD" >&2
    exit 1
  fi
  CMD+=(-initrd "$INITRD")
fi

if [ "${#EXTRA_QEMU_ARGS[@]}" -gt 0 ]; then
  CMD+=("${EXTRA_QEMU_ARGS[@]}")
fi

echo "+ ${CMD[*]}" >&2
if [ "$DRY_RUN" -eq 1 ]; then
  exit 0
fi
exec "${CMD[@]}"
