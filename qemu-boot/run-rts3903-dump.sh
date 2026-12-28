#!/usr/bin/env bash
# Boot a Realtek RTS3903 camera's flash dump to its shell (docs/realtek.md).
#
#   bash qemu-boot/run-rts3903-dump.sh dump.bin [QEMU arguments]
#
# dump.bin is a programmer's read (8 MiB, or 16 MiB holding the 8 MiB chip
# twice) or an ipctool backup.  The guest writes to a copy, which is removed
# at the end; set KEEP=file to keep it there.
set -euo pipefail

if [ $# -lt 1 ] || [ ! -f "$1" ]; then
    echo "usage: $0 dump.bin [QEMU arguments]" >&2
    exit 2
fi
dump=$1
shift
here=$(cd "$(dirname "$0")" && pwd)
qemu=${QEMU:-$here/../qemu-src/build/qemu-system-mipsel}
flash=${KEEP:-}
if [ -z "$flash" ]; then
    flash=$(mktemp)
    trap 'rm -f "$flash"' EXIT
fi

python3 -I - "$dump" "$flash" <<'PY'
import struct
import sys

MIB = 1 << 20
d = open(sys.argv[1], 'rb').read()
if d.startswith(b'---'):                # ipctool: YAML, NUL, partitions
    # the last MTD partition, "all", is the whole chip again
    pos, flat = d.index(b'\0') + 1, b''
    while pos + 4 <= len(d) and len(flat) < 8 * MIB:
        n = struct.unpack_from('<I', d, pos)[0]
        flat += d[pos + 4:pos + 4 + n]
        pos += 4 + n
    d = flat
elif len(d) == 16 * MIB and d[:8 * MIB] == d[8 * MIB:]:
    d = d[:8 * MIB]
if len(d) not in (8 * MIB, 16 * MIB):
    sys.exit('not a whole 8 or 16 MiB flash image: %d bytes' % len(d))
open(sys.argv[2], 'wb').write(d)
PY

"$qemu" -M rts3903,flash-file="$flash" -nographic -nic user "$@"
