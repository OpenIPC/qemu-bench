#!/usr/bin/env python3
"""xmsfc v2 status registers on xm530v200, and the GMAC's self-clearing FTF.

- sr1= sets SR1 at power-up (BP bits), read back with 0x05; wps=on sets
  SR3.WPS.
- trace-status=on logs every status write, the global unlock (0x98) and a
  SPI NAND feature write (0x1F), so a run that must leave the chip alone (a
  backup) can be checked to; an OP4 that writes no status register (v1
  brings every OP4 there) is not logged.
- DMA_CONTROL bit 20 (flush TX FIFO) reads back clear: the stock XM530V200
  U-Boot spins on it in its Ethernet init.

No guest: QEMU runs under qtest and this script writes the registers.

    python3 qemu/tests/test-xm-sfc-status.py [--qemu PATH]
"""
import argparse, os, sys, tempfile

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(__file__))
from qtest_harness import QTest  # noqa: E402

SFC = 0x100F4000
ADDR, OP, CMD, SRW, RW_NUM, R_SR_ID = 0x0C, 0x10, 0x14, 0x18, 0x1C, 0x30
GMAC_DMA_CONTROL = 0x10010000 + 0x1018
FTF, ST = 1 << 20, 1 << 13


V1_SFC = 0x100F0000                      # XM510
V1_OP, V1_CMD, V1_SRW, V1_BSEL = 0x08, 0x0C, 0x10, 0x18


def rdsr(q, opcode):
    q.writel(SFC + CMD, opcode)
    q.writel(SFC + RW_NUM, 0)
    q.writel(SFC + OP, 3)
    return q.readl(SFC + R_SR_ID) & 0xFF


def wrsr(q, opcode, value, nbytes=1):
    q.writel(SFC + CMD, opcode)
    q.writel(SFC + SRW, value)
    q.writel(SFC + RW_NUM, nbytes - 1)
    q.writel(SFC + OP, 4)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default=os.path.join(os.path.dirname(__file__),
                    '..', '..', 'qemu-src', 'build', 'qemu-system-arm'))
    a = ap.parse_args()
    fails = 0

    def check(ok, what):
        nonlocal fails
        print(('ok   ' if ok else 'FAIL ') + what)
        fails += not ok

    q = QTest(a.qemu, 'xm530v200', ('-global', 'xm-sfc.wps=on',
                                    '-global', 'xm-sfc.sr1=0x1c',
                                    '-global', 'xm-sfc.trace-status=on'))
    log = os.path.join(q.dir, 'qemu.err')
    try:
        check(rdsr(q, 0x05) == 0x1C, 'SR1 powers up with BP0-2 (sr1=0x1c)')
        check(rdsr(q, 0x15) & 0x04, 'SR3.WPS set at power-up (wps=on)')
        reads_only = open(log).read()
        check('status write' not in reads_only, 'status reads are not logged')

        wrsr(q, 0x01, 0x0200, 2)
        check(rdsr(q, 0x05) == 0 and rdsr(q, 0x35) == 0x02,
              'two-byte WRSR: SR1 from bits 7:0, SR2 from bits 15:8')
        wrsr(q, 0x01, 0x0000, 2)
        wrsr(q, 0x11, 0x00)
        q.writel(SFC + CMD, 0x98)
        q.writel(SFC + ADDR, 0)
        q.writel(SFC + OP, 1)
        check(rdsr(q, 0x05) == 0 and rdsr(q, 0x15) == 0, 'status writes land')
        text = open(log).read()
        check('xm-sfc: status write 0x01 = 0x0000' in text, 'SR1+SR2 write logged')
        check('xm-sfc: status write 0x11 = 0x00' in text, 'SR3 write logged')
        check('xm-sfc: global block unlock (0x98)' in text, '0x98 logged')

        q.writel(GMAC_DMA_CONTROL, FTF | ST)
        v = q.readl(GMAC_DMA_CONTROL)
        check(not (v & FTF) and (v & ST),
              'GMAC DMA_CONTROL: FTF reads back clear, ST stays (0x%08x)' % v)
    finally:
        q.close()

    q = QTest(a.qemu, 'xm530v200', ('-global', 'xm-sfc.trace-status=on',))
    try:
        check(rdsr(q, 0x05) == 0 and rdsr(q, 0x15) == 0,
              'defaults: SR1 and SR3 clear')
    finally:
        q.close()

    # v1 (XM510): every OP4 reaches the status-write path; only real status
    # write opcodes are logged.
    q = QTest(a.qemu, 'xm510', ('-global', 'xm-sfc.trace-status=on',))
    log = os.path.join(q.dir, 'qemu.err')
    try:
        for opcode in (0x02, 0x01):
            q.writel(V1_SFC + V1_CMD, opcode)
            q.writel(V1_SFC + V1_SRW, 0)
            q.writel(V1_SFC + V1_BSEL, 0)
            q.writel(V1_SFC + V1_OP, 4)
        q.readl(V1_SFC + V1_OP)
        text = open(log).read()
        check('status write 0x02' not in text, 'v1: OP4 0x02 is not logged as a status write')
        check('xm-sfc: status write 0x01 = 0x00' in text, 'v1: OP4 0x01 is')
    finally:
        q.close()

    # SPI NAND: a feature write (0x1F) to A0, the protection register.
    with tempfile.NamedTemporaryFile(suffix='.nand') as nand:
        nand.write(b'\xff' * (64 * 2112))
        nand.flush()
        q = QTest(a.qemu, 'xm530v200', ('-global', 'xm-sfc.nand-file=' + nand.name,
                                        '-global', 'xm-sfc.trace-status=on'))
        log = os.path.join(q.dir, 'qemu.err')
        try:
            q.writel(SFC + CMD, 0x1F)
            q.writel(SFC + ADDR, 0xA0)
            q.writel(SFC + SRW, 0x00)
            q.writel(SFC + RW_NUM, 0)
            q.writel(SFC + OP, 4)
            q.readl(SFC + OP)
            check('xm-sfc: NAND feature write 0xa0 = 0x00' in open(log).read(),
                  'NAND: feature write to A0 logged')
        finally:
            q.close()

    print('%d failure(s)' % fails if fails else 'all passed')
    sys.exit(1 if fails else 0)


if __name__ == '__main__':
    main()
