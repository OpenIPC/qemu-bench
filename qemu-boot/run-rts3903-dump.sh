#!/usr/bin/env bash
# WIP: boot a Realtek RTS3903 vendor dump in qemu-bench.
#
# Prerequisites (NOT satisfied in qemu-bench yet):
#   - qemu-system-mipsel built with Lexra RLX4181 CPU support
#   - qemu-bench RTS3903 machine model (hw/mips/realtek-rts.c)
#
# This script extracts parts from a 16MB SPI NOR dump and prints
# the intended QEMU command. It does NOT boot today.
set -euo pipefail

DUMP="${1:-}"
if [ -z "$DUMP" ] || [ ! -f "$DUMP" ]; then
  echo "usage: $0 /path/to/flash16m.bin" >&2
  exit 2
fi

WORK="${WORK:-$(pwd)/rts3903-dump}"
mkdir -p "$WORK"

python3 - "$DUMP" "$WORK" <<'PY'
import sys, os
d=open(sys.argv[1],'rb').read()
out=sys.argv[2]
parts = [
    ('boot',    0x000000, 0x040000),
    ('conf',    0x040000, 0x010000),
    ('kernel',  0x050000, 0x1B0000),
    ('rom',     0x200000, 0x100000),
    ('rootfs',  0x300000, 0x200000),
    ('ipc',     0x500000, 0x2F0000),
    ('conf_bak',0x7F0000, 0x010000),
]
for name,off,sz in parts:
    p=d[off:off+sz]
    open(os.path.join(out,name+'.bin'),'wb').write(p)
    print(name, hex(off), hex(sz))
# uImage payload (skip 64-byte header) for -kernel experiments
k=d[0x50000:0x50000+0x1B0000]
open(os.path.join(out,'kernel.uimage'),'wb').write(k)
open(os.path.join(out,'kernel.payload'),'wb').write(k[64:])
print('kernel payload bytes', len(k)-64)
PY

echo
echo "Intended command (once rts3903 machine + RLX4181 CPU exist):"
cat <<'CMD'
qemu-src/build/qemu-system-mipsel -M rts3903 -m 64M -nographic \
  -kernel /tmp/rts3903-dump/kernel.uimage \
  -drive if=mtd,file=/tmp/rts3903-dump/flash16m.bin,format=raw \
  -append "console=ttyS1,115200 rts-quadspi.channels=dual mtdparts=m25p80:256k(boot),64k(conf),1728k(kernel),1M(rom),2M(rootfs),3008k(ipc),64k(conf.bak),-@0(all) root=/dev/mtdblock4 ro rootfstype=squashfs" \
  -serial mon:stdio
CMD
