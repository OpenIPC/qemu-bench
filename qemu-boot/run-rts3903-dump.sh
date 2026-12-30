#!/usr/bin/env bash
# Boot a Realtek RTS3903 camera's flash dump to its shell (docs/realtek.md).
#
#   bash qemu-boot/run-rts3903-dump.sh dump.bin [QEMU arguments]
#
# dump.bin is a programmer's read (8 MiB, or 16 MiB holding the 8 MiB chip
# twice) or an ipctool backup.  The guest writes to a copy, which is removed
# at the end; set KEEP=file to keep it there.
#
# The stock application calls its vendor's cloud with the camera's identity,
# so the network has no way out.  A -nic (or -net, -netdev) among the QEMU
# arguments replaces that default.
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
if [ -n "$flash" ] && [ "$flash" -ef "$dump" ]; then
    echo "$0: KEEP is the dump itself, which the guest would write to" >&2
    exit 2
fi
nic=(-nic user,restrict=on)
for a in "$@"; do
    case $a in
        -nic | --nic | -net | --net | -netdev | --netdev) nic=() ;;
    esac
done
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
    pos, parts = d.index(b'\0') + 1, []
    while pos + 4 <= len(d):
        n = struct.unpack_from('<I', d, pos)[0]
        parts.append(d[pos + 4:pos + 4 + n])
        pos += 4 + n
    # the last MTD partition, "all", may be there: the whole chip again
    if len(parts) > 1 and len(parts[-1]) == sum(map(len, parts[:-1])):
        parts.pop()
    d = b''.join(parts)
elif len(d) == 16 * MIB and d[:8 * MIB] == d[8 * MIB:]:
    d = d[:8 * MIB]
if len(d) not in (8 * MIB, 16 * MIB):
    sys.exit('not a whole 8 or 16 MiB flash image: %d bytes' % len(d))
open(sys.argv[2], 'wb').write(d)
PY

"$qemu" -M rts3903,flash-file="$flash" -nographic "${nic[@]}" "$@"
