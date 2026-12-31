#!/usr/bin/env python3
"""The DVP pads of an XM530V200 board, under qtest.

With sensor-dvp=on the second sensor (0x32) drives the DVP data and clock
pads while it streams in a DVP mode, so that read as GPIO inputs they change;
libxmv200 tells a DVP lens from a MIPI one by it. Without the option, in
standby, in a MIPI mode, or from the first sensor, nothing drives them.

    python3 qemu/tests/test-xm-dvp.py [--qemu PATH]
"""
import argparse, os, sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(__file__))
from importlib import import_module
sns = import_module('test-xm-sensor')

PADS = 0x10020000
IN_EN, LEVEL = 1 << 12, 1 << 13


def write(q, dev, reg, val):
    return q.send(dev, sns.reg(reg, 2) + [val])


def changes(q, pad, reads=100):
    """How often the pad's level changed over so many reads."""
    seq = [q.readl(PADS + pad * 4) & LEVEL for _ in range(reads)]
    return sum(a != b for a, b in zip(seq, seq[1:]))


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

    for wired in True, False:
        q = sns.QTest(a.qemu, 'xm530v200,sensor-id=cb5c' +
                      (',sensor-dvp=on' if wired else ''))
        try:
            for pad in 224, 237, 238:
                q.writel(PADS + pad * 4, IN_EN)
            for dev in 0x30, 0x32:
                write(q, dev, 0x0100, 1)
            check(changes(q, 237) == 0, 'streaming in a MIPI mode: still')
            write(q, 0x30, 0x3000, 0xff)
            write(q, 0x30, 0x3001, 0xff)
            check(changes(q, 237) == 0, 'the first sensor: still')
            write(q, 0x32, 0x3000, 0xff)
            write(q, 0x32, 0x3001, 0xff)
            for pad in 224, 237:
                n = changes(q, pad)
                check(25 <= n <= 75 if wired else n == 0,
                      f'DVP mode, wired={wired}: pad {pad} changed {n} of 99')
            check(changes(q, 238) == 0, 'a pad beside them: still')
            q.writel(PADS + 237 * 4, 0x88)
            check(changes(q, 237) == 0, 'the pad muxed to DVP: still')
            q.writel(PADS + 237 * 4, IN_EN)
            write(q, 0x32, 0x0100, 0)
            check(changes(q, 237) == 0, 'standby: still')
        finally:
            q.close()
    fails += sns.failures       # QEMU's stderr
    print('FAILED' if fails else 'PASSED')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
