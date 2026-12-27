#!/usr/bin/env python3
"""
Build a QEMU-bootable eMMC image for `-M rv1109` from one OpenIPC release
package:

  openipc.<soc>-emmc-ultimate.tgz   eMMC (the rv1109-38x38-v10-emmc boards)
      zboot.img.<soc>: an Android boot image (the vendor U-Boot's boot_a
      partition) whose kernel is the zImage and whose second stage is the
      devicetree, rk-kernel.dtb, inside Rockchip's resource container.
      rootfs.ext2.<soc>: the root, an ext4 filesystem.

QEMU cannot boot an eMMC camera's loaders (its SPL stand-in reads the FIT
from flash-file= and reports SPI NAND, docs/rockchip.md), so the test boots
the package's own kernel with -kernel and mounts the root off the eMMC:
this script builds the eMMC the camera would carry, and the test passes
the kernel, devicetree and command line itself.

eMMC layout (7.28 GiB: the Rockchip parameter of the 8 GiB eMMC these
boards carry, checked against an MBK-IP4510A dump's GPT; the vendor
U-Boot mounts system_a, /dev/mmcblk0p6, as the root):

    LBA 0         protective MBR
    LBA 1         primary GPT (backup at the device's last LBA)
    boot_a/b      zboot.img.<soc>, what the vendor U-Boot would boot
    system_a      rootfs.ext2.<soc>, the rest of the partition erased

    LBA      0x4000  uboot_a   4 MiB      LBA 0x188800  system_b  736 MiB
             0x6000  uboot_b   4 MiB      LBA 0x2f8800  param      64 MiB
             0x8000  misc      1 MiB      LBA 0x318800  var        12 MiB
             0x8800  boot_a   16 MiB      LBA 0x31e800  update      1 GiB
            0x10800  boot_b   16 MiB      LBA 0x51e800  userdata  the rest
            0x18800  system_a 736 MiB, the root

Usage:
    rv1109-openipc-image.py PACKAGE_TGZ OUTDIR
Writes OUTDIR/{emmc.img,zImage,rk-kernel.dtb,cmdline}.
"""

import hashlib
import os
import struct
import sys
import tarfile
import zlib

# The 8 GiB eMMC's own count: the camera's GPT puts its backup header at
# LBA 15269887, and userdata runs to the last usable LBA, 33 short of it.
DEVICE_LBAS = 15269888
GPT_BLOCKS = 33             # entries plus the backup header, after the last usable LBA
FIRST_USABLE = 34           # 128 128-byte entries take LBA 2..33

# (name, first LBA, last LBA) of every partition.
PARTITIONS = [
    ("uboot_a", 0x004000, 0x005fff),
    ("uboot_b", 0x006000, 0x007fff),
    ("misc", 0x008000, 0x0087ff),
    ("boot_a", 0x008800, 0x0107ff),
    ("boot_b", 0x010800, 0x0187ff),
    ("system_a", 0x018800, 0x1887ff),
    ("system_b", 0x188800, 0x2f87ff),
    ("param", 0x2f8800, 0x3187ff),
    ("var", 0x318800, 0x31e7ff),
    ("update", 0x31e800, 0x51e7ff),
    ("userdata", 0x51e800, DEVICE_LBAS - GPT_BLOCKS - 1),
]
PART, BOOT, SYSTEM = dict((p[0], p) for p in PARTITIONS), "boot_a", "system_a"

# The kernel mounts this (the vendor U-Boot passes system_a's PARTUUID of
# the same partition).
CMDLINE = "console=ttyFIQ0 root=/dev/mmcblk0p6 rootfstype=ext4 rw rootwait"

LINUX_FS_GUID = bytes((0xaf, 0x3d, 0xc6, 0x0f, 0x83, 0x48, 0x72, 0x47,
                       0x8e, 0x79, 0x3d, 0x69, 0xd8, 0x47, 0x7d, 0xe4))
FDT_MAGIC = b"\xd0\x0d\xfe\xed"


def member(tgz, prefix):
    """The file whose name starts with prefix: (data, its SoC suffix), or
    (None, None)."""
    with tarfile.open(tgz) as t:
        for m in t.getmembers():
            name = os.path.basename(m.name)
            if (m.isfile() and name.startswith(prefix)
                    and not name.endswith(".md5sum")):
                return t.extractfile(m).read(), name[len(prefix):]
    return None, None


def bootimg_parts(d):
    """(kernel, second stage) of an Android boot image."""
    if d[:8] != b"ANDROID!":
        sys.exit("zboot.img: no Android boot image at 0")
    ksize, _, rsize, _, ssize, _ = struct.unpack_from("<6I", d, 8)
    page, = struct.unpack_from("<I", d, 36)
    if not ksize or not ssize:
        sys.exit("zboot.img: no kernel or devicetree in the boot image")

    def at(n):
        return (n + page - 1) // page

    kernel = d[page:page + at(ksize) * page][:ksize]
    off = page * (1 + at(ksize) + at(rsize))
    second = d[off:off + at(ssize) * page][:ssize]
    return kernel, second


def fdt_of(blob):
    """The flattened devicetree inside the second stage: a raw FDT, or
    Rockchip's resource container around rk-kernel.dtb."""
    i = blob.find(FDT_MAGIC)
    if i < 0:
        sys.exit("zboot.img: no flattened devicetree in the boot image's"
                 " second stage")
    size, = struct.unpack_from(">I", blob, i + 4)
    if i + size > len(blob):
        sys.exit("zboot.img: devicetree truncated")
    return blob[i:i + size]


def gpt_entries():
    ents = bytearray(128 * 128)
    for i, (name, first, last) in enumerate(PARTITIONS):
        base = i * 128
        ents[base:base + 16] = LINUX_FS_GUID
        ents[base + 16:base + 32] = hashlib.md5(
            b"qemu-bench rv1109 openipc " + name.encode()).digest()
        struct.pack_into("<QQQ", ents, base + 32, first, last, 0)
        ents[base + 56:base + 56 + 2 * len(name)] = name.encode("utf-16-le")
    return ents


def gpt_header(cur, alt, ent_lba, ent_crc):
    h = bytearray(92)
    h[0:8] = b"EFI PART"
    struct.pack_into("<III4sQQQQ16sQII", h, 8, 0x10000, 92, 0, b"",
                     cur, alt, FIRST_USABLE, DEVICE_LBAS - GPT_BLOCKS - 1,
                     hashlib.md5(b"qemu-bench rv1109 openipc disk").digest(),
                     ent_lba, 128, 128)
    struct.pack_into("<I", h, 88, ent_crc)
    struct.pack_into("<I", h, 16, 0)
    struct.pack_into("<I", h, 16, zlib.crc32(bytes(h)))
    return bytes(h) + bytes(512 - 92)


def protective_mbr():
    mbr = bytearray(512)
    struct.pack_into("<B3sB3sII", mbr, 446, 0, b"\x00\x02\x00", 0xee,
                     b"\xff\xff\xff", 1, min(DEVICE_LBAS - 1, 0xffffffff))
    mbr[510:512] = b"\x55\xaa"
    return bytes(mbr)


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    tgz, out = sys.argv[1:]

    zboot, soc = member(tgz, "zboot.img.")
    if zboot is None:
        sys.exit("%s: no zboot.img.*" % tgz)
    rootfs, _ = member(tgz, "rootfs.ext")
    if rootfs is None:
        sys.exit("%s: no rootfs.ext2.*" % tgz)
    if rootfs[1024 + 56:1024 + 58] != b"\x53\xef":
        sys.exit("rootfs.ext2: no ext superblock magic")
    if len(rootfs) > (PART[SYSTEM][2] - PART[SYSTEM][1] + 1) * 512:
        sys.exit("rootfs.ext2: too big for %s" % SYSTEM)
    kernel, second = bootimg_parts(zboot)
    dtb = fdt_of(second)
    if len(zboot) > (PART[BOOT][2] - PART[BOOT][1] + 1) * 512:
        sys.exit("zboot.img: too big for %s" % BOOT)

    os.makedirs(out, exist_ok=True)
    ents = gpt_entries()
    ecrc = zlib.crc32(ents)
    last = DEVICE_LBAS - 1

    img = open(os.path.join(out, "emmc.img"), "wb+")
    img.truncate(DEVICE_LBAS * 512)         # sparse: only what is written
    img.seek(0)
    img.write(protective_mbr())
    img.seek(512)
    img.write(gpt_header(1, last, 2, ecrc))
    img.seek(2 * 512)
    img.write(ents)
    for p in (BOOT, BOOT.replace("a", "b")):
        img.seek(PART[p][1] * 512)
        img.write(zboot)
    img.seek(PART[SYSTEM][1] * 512)
    img.write(rootfs)
    img.seek((last - GPT_BLOCKS + 1) * 512)
    img.write(ents)
    img.seek(last * 512)
    img.write(gpt_header(last, 1, last - GPT_BLOCKS + 1, ecrc))
    img.close()

    for f, data in (("zImage", kernel), ("rk-kernel.dtb", dtb),
                    ("cmdline", CMDLINE.encode())):
        with open(os.path.join(out, f), "wb") as fh:
            fh.write(data)
    print("%s: %d partitions, zboot %d KiB at %s/%s LBA %#x, rootfs %d MiB"
          " at %s LBA %#x, zImage %d KiB, dtb %d bytes"
          % (out, len(PARTITIONS), len(zboot) >> 10, soc, BOOT,
             PART[BOOT][1], len(rootfs) >> 20, SYSTEM, PART[SYSTEM][1],
             len(kernel) >> 10, len(dtb)))


if __name__ == "__main__":
    main()
