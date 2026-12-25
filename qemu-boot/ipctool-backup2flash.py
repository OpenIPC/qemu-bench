#!/usr/bin/env python3
"""Turn an "ipctool backup" file into the raw flash image it was read from.

A backup is ipctool's YAML report, a NUL, then every flash partition in
order, each a little-endian 32-bit length and its bytes:

    python3 qemu-boot/ipctool-backup2flash.py camera-backup.bin nor.bin

The partitions are laid end to end, as they are on the chip.  Each length
is checked against the report's, and each SHA1 (its first 8 hex digits)
where the report gives one -- it gives none for a partition the camera had
mounted writable.  Nothing is written unless all of them agree.

The report also says how the camera's own flash driver erases ("block: 4K")
and names no chip.  It matters to QEMU's default W25Q64: a vendor kernel
that erases 64 KiB on one chip and 4 KiB on another finds a JFFS2 laid out
for the other empty, and formats it.  See docs/fullhan.md, flash-type.

A backup holds the camera's settings, passwords included.
"""

import argparse
import hashlib
import os
import re
import struct
import sys


def fail(msg):
    sys.exit('ipctool-backup2flash: ' + msg)


def partitions(report):
    """(name, size, sha1 or None) of each partition the report lists"""
    out = []
    for item in re.split(r'^ *- (?=name: )', report, flags=re.M)[1:]:
        name = re.match(r'name: *(\S+)', item)
        size = re.search(r'^ +size: *(0x[0-9a-fA-F]+|\d+)', item, re.M)
        sha1 = re.search(r'^ +sha1: *["\']?([0-9a-fA-F]+)', item, re.M)
        if not name or not size:
            continue
        out.append((name[1], int(size[1], 0), sha1[1].lower() if sha1
                    else None))
    return out


def main():
    ap = argparse.ArgumentParser(
        description='Unpack an ipctool backup into a raw flash image.')
    ap.add_argument('backup')
    ap.add_argument('image')
    args = ap.parse_args()

    with open(args.backup, 'rb') as f:
        data = f.read()
    pos = data.find(b'\0')
    if pos < 0:
        fail('no report: not an ipctool backup')
    parts = partitions(data[:pos].decode('utf-8', 'replace'))
    if not parts:
        fail('the report lists no partitions: not an ipctool backup')
    if os.path.exists(args.image) and os.path.samefile(args.backup,
                                                       args.image):
        fail('the image would overwrite the backup')

    pos += 1
    out = bytearray()
    for name, size, sha1 in parts:
        if pos + 4 > len(data):
            fail('the file ends before partition %s' % name)
        length, = struct.unpack_from('<I', data, pos)
        body = data[pos + 4:pos + 4 + length]
        if length != size or len(body) != size:
            fail('partition %s: 0x%x bytes, %d in the file, the report says '
                 '0x%x' % (name, length, len(body), size))
        digest = hashlib.sha1(body).hexdigest()
        if sha1 and not digest.startswith(sha1):
            fail('partition %s: SHA1 %s, the report says %s' %
                 (name, digest[:len(sha1)], sha1))
        print('0x%08x 0x%08x %-12s %s' % (len(out), size, name,
              'SHA1 matches' if sha1 else 'no SHA1 in the report'))
        out += body
        pos += 4 + length
    if pos != len(data):
        fail('%d bytes after the last partition' % (len(data) - pos))
    with open(args.image, 'wb') as f:
        f.write(out)
    print('%s: %d bytes' % (args.image, len(out)))


if __name__ == '__main__':
    main()
