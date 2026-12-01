#!/usr/bin/env python3
"""Lay a Dahua NVR upgrade package (.bin) out as the flash it installs.

    python3 qemu-boot/dahua-pkg2flash.py PACKAGE.bin flash.bin [--size 128M]
            [--set KEY=VALUE ...] [--no-env]

The package is a zip whose "PK" magic is replaced by "DH".  Each *.img in it
is a legacy uImage header (64 bytes) whose load and entry fields hold its
flash partition's start and end as 0xa0000000 + offset; the package's
Install.lua writes the file from byte 64 on at the partition start, and so
does this.  The rest of the flash (logs, config, backup...) stays erased.

Only unencrypted packages work: from 2019 on (V4.000 R.190809) Dahua NVR
packages encrypt every image but U-Boot.  Tested with
DH_NVR2XXX-W-4KS2_MultiLang_V3.216.0000000.0.R.180705.bin (Hi3536C,
board NVR2X-4KS3, 128 MiB SPI NAND; machine hi3536cv100).

The U-Boot environment (partition "env", 0x300000, 128 KiB, CRC32) is
written too: U-Boot's compiled-in defaults (read from the package's U-Boot)
plus the keys it adds on its first boot (its forced table, the auto-IP /
TFTP settings, zero IDs, the default MACs).  Without them it applies its
defaults again at every boot, among them dh_keyboard=1, with which the
kernel turns its console off.  Here dh_keyboard=0, so the kernel log is on
the serial console; --set changes any key.

Boot it (on a copy: the guest writes back to the file):

    qemu-system-arm -M hi3536cv100,flash-file=flash.bin,gpio-high=0:0x38,codec=nau88c10 \\
        -global hisi-fmc.nand-jedec=0xEFAA21 -global hisi-fmc.nand-oob-size=64 \\
        -global hisi-gmac.phy-id=0x1cc915 -global hisi-gmac.phy-bcast=on \\
        -nic user,net=192.168.1.0/24,host=192.168.1.1,hostfwd=tcp::8080-192.168.1.108:80 \\
        -serial mon:stdio

gpio-high=0:0x38 straps the board ID of a DHI-NVR2104-W-4KS2 (the
driverbox reads GPIO0[7:0]; all low is a DH-NVR2204-HDS3, which this
firmware calls "Illegal Firmware").  See CLAUDE.md, "Dahua NVR".
"""
import argparse
import io
import struct
import sys
import zipfile
import zlib

UIMAGE_MAGIC = b'\x27\x05\x19\x56'
ENV_OFF, ENV_SIZE = 0x300000, 0x20000

# what U-Boot adds to its compiled-in defaults on the first boot (V3.216's
# U-Boot 2010.06-svn3225), all of it generic: no board identity
FIRST_BOOT = [
    ('appauto', '1'), ('dh_keyboard', '0'), ('load_modules', '1'),
    ('sysbackup', '0'),
    ('da', 'tftp u-boot.bin.img; flwrite'),
    ('dr', 'tftp romfs-x.squashfs.img; flwrite'),
    ('du', 'tftp user-x.squashfs.img; flwrite'),
    ('dw', 'tftp web-x.squashfs.img; flwrite'),
    ('dl', 'tftp logo-x.squashfs.img; flwrite'),
    ('dc', 'tftp custom-x.squashfs.img; flwrite'),
    ('up', 'tftp update.img; flwrite'),
    ('tk', 'tftp uImage; bootm'),
    ('pm', 'tftp 575s_PMX.img; flwrite'),
    ('autosip', '192.168.254.254'), ('autolip', '192.168.1.108'),
    ('autonm', '255.255.255.0'), ('autogw', '192.168.1.1'),
    ('netretry', 'no'), ('updatetimeout', '1000'), ('tftptimeout', '1000'),
    ('ID', '0' * 18), ('DEVID', '0' * 32),
    ('ethaddr', '00:00:23:34:45:66'), ('eth1addr', '00:00:23:34:45:77'),
    ('serverip', '255.255.255.255'), ('ipaddr', '255.255.255.255'),
    ('gatewayip', '255.255.255.255'), ('netmask', '255.255.0.0'),
    ('restore', '0'),
]


def size_arg(s):
    mult = {'K': 1 << 10, 'M': 1 << 20, 'G': 1 << 30}.get(s[-1:].upper(), 1)
    return int(s[:-1] if mult > 1 else s, 0) * mult


def default_env(uboot):
    """U-Boot's compiled-in environment: the NUL-separated block that
    starts with bootargs= and ends with an empty string."""
    i = uboot.find(b'bootargs=')
    if i < 0:
        sys.exit('no default environment in the package\'s U-Boot')
    end = uboot.find(b'\0\0', i)
    out = []
    for kv in uboot[i:end].split(b'\0'):
        k, _, v = kv.decode('latin-1').partition('=')
        out.append((k, v))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('package')
    ap.add_argument('output')
    ap.add_argument('--size', type=size_arg, default=128 << 20)
    ap.add_argument('--set', action='append', default=[], metavar='KEY=VALUE')
    ap.add_argument('--no-env', action='store_true',
                    help='leave the env partition erased')
    args = ap.parse_args()
    if not args.no_env and args.size < ENV_OFF + ENV_SIZE:
        sys.exit('--size 0x%x leaves no room for the environment at 0x%x '
                 '(or use --no-env)' % (args.size, ENV_OFF))

    data = bytearray(open(args.package, 'rb').read())
    if data[:2] == b'DH':
        data[:2] = b'PK'
    z = zipfile.ZipFile(io.BytesIO(bytes(data)))
    flash = bytearray(b'\xff' * args.size)
    uboot = None
    for info in z.infolist():
        if not info.filename.endswith('.img'):
            continue
        img = z.read(info)
        if img[:4] != UIMAGE_MAGIC:
            print('skip %s (no uImage header)' % info.filename)
            continue
        start, end = (v - 0xa0000000 for v in struct.unpack('>II', img[16:24]))
        body = img[64:]
        if start < 0 or end > args.size or len(body) > end - start:
            sys.exit('%s: 0x%x bytes do not fit 0x%x-0x%x' %
                     (info.filename, len(body), start, end))
        flash[start:start + len(body)] = body
        if start == 0:
            uboot = body
        print('%-26s 0x%08x-0x%08x 0x%x' % (info.filename, start, end,
                                             len(body)))

    if not args.no_env:
        if uboot is None:
            sys.exit('no U-Boot (partition at 0) in the package')
        env = dict(default_env(uboot))
        env.update(FIRST_BOOT)
        for kv in args.set:
            k, sep, v = kv.partition('=')
            if not sep:
                sys.exit('--set %s: not KEY=VALUE' % kv)
            env[k] = v
        blob = b'\0'.join(('%s=%s' % kv).encode('latin-1')
                          for kv in env.items()) + b'\0\0'
        if len(blob) > ENV_SIZE - 4:
            sys.exit('environment too large')
        blob = blob.ljust(ENV_SIZE - 4, b'\0')
        flash[ENV_OFF:ENV_OFF + ENV_SIZE] = (
            struct.pack('<I', zlib.crc32(blob)) + blob)
        print('%-26s 0x%08x-0x%08x %d variables' %
              ('env', ENV_OFF, ENV_OFF + ENV_SIZE, len(env)))

    open(args.output, 'wb').write(flash)


if __name__ == '__main__':
    main()
