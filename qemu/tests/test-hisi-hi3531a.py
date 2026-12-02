#!/usr/bin/env python3
"""Hi3531A: what the vendor 3.10 kernel (mach-hi3531a) needs of the machine.

OpenIPC's hi3531a_lite (kernel hisilicon-hi3521a, mach-hi3531a, board 8000)
and Xiongmai's AHB7016T-MH-V2 run that kernel.  Before this model had them
it stayed silent after "Uncompressing Linux":

- get_bus_clk() reads CRG20 (0x50) peri_axi_cksel[1:0]; 0 out of reset made
  the SP804 rate (a quarter of it) zero, a division by zero;
- the UARTs are AMBA devices with 64 KiB resources: the bus probe reads the
  PrimeCell ID at +0xffe0, past a 4 KiB PL011;
- gic_get_cpumask() wants a non-zero ITARGETSR, which a one-CPU GIC reads as
  zero; the chip has two A9s, CPU1 held by CRG32 (0x80) bit 4, released by
  hi3531a_boot_secondary() after it writes its trampoline at physical 0.

    python3 qemu/tests/test-hisi-hi3531a.py [--qemu PATH]
"""
import argparse
import os
import sys
import tempfile

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(__file__))
from qtest_harness import QTest  # noqa: E402

CRG = 0x12040000
SYSCTL = 0x12050000
MPCORE = 0x10300000             # SCU +0, GIC CPU +0x100, distributor +0x1000

failures = 0


def check(what, got, want):
    global failures
    ok = got == want
    failures += not ok
    print('  %s: %s (%s)' % ('PASS' if ok else 'FAIL', what,
                             hex(got) if isinstance(got, int) else got))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default='./qemu-src/build/qemu-system-arm')
    args = ap.parse_args()

    print('hi3531a: the vendor 3.10 kernel\'s view')
    # a blank NOR, so UART 0 is the board's PL011 (not the boot ROM's
    # download console, which a machine without flash or kernel stands up)
    tmp = tempfile.mkdtemp()
    nor = os.path.join(tmp, 'nor.bin')
    with open(nor, 'wb') as f:
        f.write(b'\xff' * (1 << 20))
    qt = QTest(args.qemu, 'hi3531a,flash-file=' + nor)
    try:
        check('CRG20 peri_axi_cksel = 1 (250 MHz), sys bus 250 MHz',
              qt.readl(CRG + 0x50), 0x9)
        check('CRG32 holds CPU1 in reset (bit 4)',
              qt.readl(CRG + 0x80) >> 4 & 1, 1)
        check('SCU: two cores', qt.readl(MPCORE + 0x04) & 3, 1)
        check('GIC ITARGETSR0 names CPU 0',
              qt.readl(MPCORE + 0x1000 + 0x800), 0x01010101)
        check('SC_SYSID0..3 bytes: 0x3531A100',
              [qt.readl(SYSCTL + 0xEE0 + 4 * i) & 0xFF for i in range(4)],
              [0x00, 0xA1, 0x31, 0x35])
        for n, base in enumerate((0x12080000, 0x12090000, 0x120A0000,
                                  0x12130000)):
            check('UART%d: PrimeCell ID at +0xffe0 (64 KiB AMBA resource)'
                  % n, [qt.readl(base + 0xFFE0 + 4 * i) for i in range(8)],
                  [0x11, 0x10, 0x14, 0x00, 0x0D, 0xF0, 0x05, 0xB1])
    finally:
        qt.close()
        os.unlink(nor)
        os.rmdir(tmp)
    print('%d failure(s)' % failures)
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
