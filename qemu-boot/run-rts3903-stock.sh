#!/usr/bin/env bash
# Boot the stock RTS3903 kernel (vendor dump) in qemu-bench for bring-up.
#
# Uses the dumped vendor uImage (kernel_good.uimage) with an optional initramfs.
# No real camera / no flash required.
#
# Usage:
#   ./qemu-boot/run-rts3903-stock.sh [options] [-- <extra qemu args...>]
#
# Options:
#   -k PATH   Kernel uImage (default: /home/thedayg0ne/work/rts3903/dumps/kernel_good.uimage)
#   -i PATH   Initramfs cpio (default: none; e.g. /home/thedayg0ne/work/rts3903/initramfs-openipc.cpio)
#   -a STR    Kernel append/cmdline
#             (default: "console=ttyS0,115200 rdinit=/init panic=1")
#   -s SPEC   Serial chardev (default: mon:stdio; e.g. file:/tmp/rts3903-stock.log)
#   -m SIZE   RAM size (default: 64M)
#   -n        Dry-run: print the command and exit
#   -h        Show this help
#
# Environment overrides: QEMU, KERNEL, INITRD, APPEND, SERIAL, MEM
#
# Notes:
#   - RTS3903 bring-up console is ttyS0 at MMIO 0x18810100 (regshift=2), 8250 16550A.
#   - Stock firmware bootargs (for reference, when using real flash/rootfs):
#       console=ttyS1,115200 rts-quadspi.channels=dual mtdparts=m25p80:256k(boot),64k(conf),1728k(kernel),1M(rom),2M(rootfs),3008k(ipc),64k(conf.bak),-@0(all) root=/dev/mtdblock4 ro rootfstype=squashfs
#     (The qemu rts3903 machine maps serial_hd(0) to the UART at 0x18810100; use
#      console=ttyS0 or ttyS1 depending on the kernel config/DTB naming.)
#   - The rts3903 machine currently loads the kernel but does NOT wire -initrd into
#     guest memory. If the kernel lacks a built-in initramfs, either use a kernel
#     with CONFIG_INITRAMFS_SOURCE or extend hw/mips/realtek-rts.c to place the initrd.
#   - Extra args after "--" are passed through to QEMU.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(dirname "$SCRIPT_DIR")"

QEMU="${QEMU:-$REPO_ROOT/qemu-src/build/qemu-system-mipsel}"
KERNEL="${KERNEL:-/home/thedayg0ne/work/rts3903/dumps/kernel_good.uimage}"
INITRD="${INITRD:-}"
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
