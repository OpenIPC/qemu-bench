#!/usr/bin/env python3
"""Register-level checks of axera-spi-nand as an AX630C board's GD5F2GM7.

The AX630C Uniview IPC_G6218 boards (OpenIPC/firmware#3176) keep their
firmware on a GigaDevice GD5F2GM7UEYIG behind spi4 (0x01a00000), and a
programmer's read of it holds each page's 128-byte spare area after its
2048 data bytes. With flash-type=spi-nand, axera-spi-nand serves such a
read: this script plays Linux's spinand core at the controller's DR and
checks that

  - READ ID answers the dummy byte, then 0xc8 0x92, which the AX620E SDK's
    4.19 gigadevice.c matches to "GD5F2GM7UExxG";
  - PAGE READ + READ FROM CACHE return a page's data, and at column 2048
    its spare area as the file holds it (a bad-block marker included);
  - PROGRAM LOAD + PROGRAM EXECUTE and BLOCK ERASE land in the file's data
    and spare area, and nothing is written without WRITE ENABLE;
  - a file that is not whole 2048+128-byte pages, and flash-type=spi-nand
    with no -kernel, are refused;
  - sensor=sc850sl,sensor-bus=0 puts the SC850SL on i2c0 at 0x30;
  - with no properties it is still the AX620U board's MX35LF1GE4AB over
    a flat file: its ID, data at row * 2048, an erased spare area, and
    program touching the data only.

    python3 qemu/tests/test-axera-spi-nand.py [--qemu PATH]
"""
import argparse
import os
import shutil
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from qtest_harness import QTest  # noqa: E402

SPI4 = 0x01a00000
I2C0 = 0x04850000
# dw-i2c (DesignWare DW_apb_i2c): IC_TAR, IC_DATA_CMD and its CMD/STOP/
# RESTART bits, IC_ENABLE, IC_RXFLR, IC_RAW_INTR_STAT's TX_ABRT
IC_TAR, IC_DATA_CMD, IC_ENABLE, IC_RXFLR, IC_RAW_INTR = 0x04, 0x10, 0x6c, 0x78, 0x34
CMD_READ, CMD_STOP, CMD_RESTART, TX_ABRT = 1 << 8, 1 << 9, 1 << 10, 1 << 6
SSIENR, SER, DR = 0x08, 0x10, 0x60
PAGE, OOB, PPB, BLOCKS = 2048, 128, 64, 8
STRIDE = PAGE + OOB
GLOBALS = ['-global', 'axera-spi-nand.id=0xc892',
           '-global', 'axera-spi-nand.oob-size=128',
           '-global', 'axera-spi-nand.oob-in-file=on']

failures = []


def tiny_fdt():
    """A devicetree blob the machine accepts for -kernel: the root with
    2-cell addresses, /chosen and /memory (nothing runs under qtest)."""
    import struct
    strings = b''
    off = {}

    def name_off(n):
        nonlocal strings
        if n not in off:
            off[n] = len(strings)
            strings += n.encode() + b'\0'
        return off[n]

    def node(n):
        b = n.encode() + b'\0'
        return struct.pack('>I', 1) + b + b'\0' * (-len(b) % 4)

    def prop(n, v):
        return (struct.pack('>III', 3, len(v), name_off(n)) + v +
                b'\0' * (-len(v) % 4))

    st = (node('') + prop('#address-cells', struct.pack('>I', 2)) +
          prop('#size-cells', struct.pack('>I', 2)) +
          node('chosen') + struct.pack('>I', 2) +
          node('memory') + prop('device_type', b'memory\0') +
          prop('reg', struct.pack('>QQ', 0x40000000, 0x20000000)) +
          struct.pack('>I', 2) + struct.pack('>II', 2, 9))
    rsv = bytes(16)
    hdr = 40
    total = hdr + len(rsv) + len(st) + len(strings)
    return struct.pack('>10I', 0xd00dfeed, total, hdr + len(rsv), hdr + len(rsv)
                       + len(st), hdr, 17, 16, 0, len(strings), len(st)) + \
        rsv + st + strings


def check(cond, what):
    print(('ok   ' if cond else 'FAIL ') + what)
    if not cond:
        failures.append(what)


def page_bytes(row):
    """A page's data and spare area: each byte says where it is."""
    data = bytes((row * 7 + i) & 0xff for i in range(PAGE))
    oob = bytes((0xa0 + row + i) & 0xff for i in range(OOB))
    return data, oob


class Nand:
    def __init__(self, q):
        self.q = q
        q.writel(SPI4 + SSIENR, 1)
        q.writel(SPI4 + SER, 1)

    def send(self, *b):
        for x in b:
            self.q.writel(SPI4 + DR, x)

    def recv(self, n):
        return bytes(self.q.readl(SPI4 + DR) & 0xff for _ in range(n))

    def end(self):
        """Chip select off, as the spi-mem transfer ends."""
        self.q.writel(SPI4 + SER, 0)
        self.q.writel(SPI4 + SER, 1)

    def read(self, row, col, n):
        self.send(0x13, row >> 16, (row >> 8) & 0xff, row & 0xff)
        self.send(0x03, col >> 8, col & 0xff, 0)
        return self.recv(n)

    def program(self, row, col, data, wren=True):
        if wren:
            self.send(0x06)
        self.send(0x02, col >> 8, col & 0xff, *data)
        self.end()
        self.send(0x10, row >> 16, (row >> 8) & 0xff, row & 0xff)

    def erase(self, row):
        self.send(0x06)
        self.send(0xd8, row >> 16, (row >> 8) & 0xff, row & 0xff)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default=os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        '../../qemu-src/build/qemu-system-aarch64'))
    qemu = ap.parse_args().qemu

    work = tempfile.mkdtemp()
    try:
        return run(qemu, work)
    finally:
        shutil.rmtree(work, ignore_errors=True)


def sensor_reg(q, reg):
    """One SC850SL register over i2c0 as the vendor's sensor library
    reads it: the 16-bit address written, then a byte read after a
    repeated start. None when the controller reports an abort."""
    q.writel(I2C0 + IC_ENABLE, 0)
    q.writel(I2C0 + IC_TAR, 0x30)
    q.writel(I2C0 + IC_ENABLE, 1)
    q.writel(I2C0 + IC_DATA_CMD, reg >> 8)
    q.writel(I2C0 + IC_DATA_CMD, reg & 0xff)
    q.writel(I2C0 + IC_DATA_CMD, CMD_READ | CMD_RESTART | CMD_STOP)
    if q.readl(I2C0 + IC_RAW_INTR) & TX_ABRT or not q.readl(I2C0 + IC_RXFLR):
        return None
    return q.readl(I2C0 + IC_DATA_CMD) & 0xff


BIG_SPARE = bytes(0x5a + i % 0xa0 for i in range(256))


def run(qemu, work):
    flash = os.path.join(work, 'flash.bin')
    kernel = os.path.join(work, 'Image')
    with open(kernel, 'wb') as f:
        f.write(bytes(4096))
    dtb = os.path.join(work, 'board.dtb')
    with open(dtb, 'wb') as f:
        f.write(tiny_fdt())
    boot = ['-kernel', kernel, '-dtb', dtb]
    image = bytearray()
    for row in range(BLOCKS * PPB):
        data, oob = page_bytes(row)
        image += data + oob
    image[5 * PPB * STRIDE + PAGE] = 0x00     # block 5: a bad-block marker
    with open(flash, 'wb') as f:
        f.write(image)

    machine = ('ax620e,chip=ax630c,flash-type=spi-nand,flash-file=' + flash)
    q = QTest(qemu, machine, [*boot, *GLOBALS])
    try:
        nand = Nand(q)
        nand.send(0x9f)
        check(nand.recv(4) == bytes([0x00, 0xc8, 0x92, 0x00]),
              'READ ID: dummy, then GigaDevice 0xc8 and GD5F2GM7 0x92')

        data, oob = page_bytes(3)
        check(nand.read(3, 0, 16) == data[:16], 'page 3: data from column 0')
        check(nand.read(3, PAGE, OOB) == oob,
              'page 3: the spare area from column 2048, as the file holds it')
        check(nand.read(5 * PPB, PAGE, 1) == b'\x00',
              'block 5: its bad-block marker reads back')
        check(nand.read(3, PAGE + OOB, 4) == b'\xff' * 4,
              'past the spare area: erased')

        nand.erase(PPB)                     # block 1
        check(nand.read(PPB + 2, 0, 8) == b'\xff' * 8 and
              nand.read(PPB + 2, PAGE, 8) == b'\xff' * 8,
              'BLOCK ERASE: block 1 reads erased, data and spare area')
        nand.program(PPB + 2, 0, b'\x12\x34\x56\x78')
        nand.program(PPB + 2, PAGE + 4, b'\x5a\xa5')
        check(nand.read(PPB + 2, 0, 4) == b'\x12\x34\x56\x78' and
              nand.read(PPB + 2, PAGE + 4, 2) == b'\x5a\xa5',
              'PROGRAM: data and spare area read back')
        nand.program(PPB + 3, 0, b'\x00\x00', wren=False)
        check(nand.read(PPB + 3, 0, 2) == b'\xff\xff',
              'PROGRAM EXECUTE without WRITE ENABLE writes nothing')
    finally:
        q.close()
    # the model writes the read back only as its memory; what the guest
    # saw is the check above -- and the file the run started from is whole
    check(os.path.getsize(flash) == len(image), 'the flash file kept its size')
    # Persistence: the program/erase above are written back to the image
    # (axera-spi-nand opens it O_RDWR), so they survive a reboot -- what a
    # sysupgrade or ubiupdatevol into the `program` volume relies on.
    with open(flash, 'rb') as f:
        f.seek((PPB + 2) * STRIDE)
        check(f.read(4) == b'\x12\x34\x56\x78',
              'a PROGRAM EXECUTE is written back to the image (persists)')
        f.seek(PPB * STRIDE)
        check(f.read(8) == b'\xff' * 8,
              'a BLOCK ERASE is written back to the image (persists)')
        f.seek((PPB + 2) * STRIDE + PAGE + 4)
        check(f.read(2) == b'\x5a\xa5',
              'a spare-area PROGRAM is written back to the image (persists)')

    # the defaults: the AX620U board's part, a flat file of data only
    flat = os.path.join(work, 'flat.bin')
    with open(flat, 'wb') as f:
        f.write(b''.join(page_bytes(r)[0] for r in range(BLOCKS * PPB)))
    q = QTest(qemu, 'ax620e,chip=ax630c,flash-type=spi-nand,flash-file=' +
              flat, boot)
    try:
        nand = Nand(q)
        nand.send(0x9f)
        check(nand.recv(4) == bytes([0x00, 0xc2, 0x12, 0x00]),
              'defaults: READ ID is the MX35LF1GE4AB, 0xc2 0x12')
        check(nand.read(7, 0, 16) == page_bytes(7)[0][:16],
              'defaults: a flat file, page 7 at 7 * 2048')
        check(nand.read(7, PAGE, 64) == b'\xff' * 64,
              'defaults: the spare area reads erased')
        nand.erase(PPB)
        nand.program(PPB, PAGE - 2, b'\x11\x22\x33\x44')
        check(nand.read(PPB, PAGE - 2, 2) == b'\x11\x22' and
              nand.read(PPB + 1, 0, 2) == b'\xff\xff',
              'defaults: program keeps to the page\'s data, not the next page')
    finally:
        q.close()
    # flat image on disk: the program persisted at the page's data, and did
    # not write past the page end into the next page (no spare area to spill).
    with open(flat, 'rb') as f:
        # only the two in-page bytes land; 0x33 0x44 are past the page's data
        # (a flat image has no spare to hold them) and are dropped.
        f.seek(PPB * PAGE + PAGE - 2)
        check(f.read(2) == b'\x11\x22',
              'defaults: a flat-image PROGRAM is written back (persists)')
        f.seek((PPB + 1) * PAGE)
        check(f.read(2) == b'\xff\xff',
              'defaults: nothing spilled past the page into the erased next page')

    with open(flash, 'ab') as f:
        f.write(b'\xff' * 100)
    r = subprocess.run([qemu, '-M', machine, *boot, *GLOBALS,
                        '-display', 'none', '-nodefaults', '-S',
                        '-machine', 'accel=qtest', '-qtest', 'null'],
                       capture_output=True, text=True, timeout=30)
    check(r.returncode != 0 and 'oob-in-file' in r.stderr,
          'a file of partial pages is refused')

    r = subprocess.run([qemu, '-M', machine, *GLOBALS, '-display', 'none',
                        '-nodefaults', '-S'],
                       capture_output=True, text=True, timeout=30)
    check(r.returncode != 0 and 'needs' not in r.stderr and
          'boots by -kernel' in r.stderr,
          'flash-type=spi-nand without -kernel or uboot-file= is refused')

    q = QTest(qemu, 'ax620e,chip=ax630c,sensor=sc850sl,sensor-bus=0', boot)
    try:
        hi, lo = sensor_reg(q, 0x3107), sensor_reg(q, 0x3108)
        check((hi, lo) == (0x9d, 0x1e),
              'sensor=sc850sl,sensor-bus=0: i2c0 at 0x30 reads 0x3107:0x3108 '
              '= 0x9d1e (got %s, %s)' % (hi, lo))
    finally:
        q.close()

    # the largest geometry the model takes: one READ FROM CACHE from
    # column 0 returns a 4096+256 page's data and its whole spare area
    big = os.path.join(work, 'big.bin')
    with open(big, 'wb') as f:
        f.write(bytes(range(256)) * 16 + BIG_SPARE)
        f.write(b'\xff' * (4352 * 63))
    q = QTest(qemu, 'ax620e,chip=ax630c,flash-type=spi-nand,flash-file=' +
              big, [*boot, '-global', 'axera-spi-nand.page-size=4096',
                    '-global', 'axera-spi-nand.oob-size=256',
                    '-global', 'axera-spi-nand.oob-in-file=on'])
    try:
        got = Nand(q).read(0, 0, 4352)
        # no byte of it is zero, which is what an exhausted queue reads
        check(got[:4096] == bytes(range(256)) * 16 and got[4096:] == BIG_SPARE,
              '4096+256: one cache read reaches the last spare byte')
    finally:
        q.close()

    print('%d failure(s)' % len(failures))
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
