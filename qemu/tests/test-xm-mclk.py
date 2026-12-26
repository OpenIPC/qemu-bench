#!/usr/bin/env python3
"""XM535's clock write protection and the sensors' clock, under qtest.

The clock registers (0x20000000, below +0x80) take a write only while +0 has
bit 0 set, and a sensor answers on I2C only with GPIO37 muxed to MCLK and the
divider +0x44 set. OpenIPC's open_sys.ko missed the first and libxmv200 the
second, and no sensor was found on the camera (OpenIPC/firmware#3376) while
both worked here. XM530V200 is not modelled so: its sensors always answer.

    python3 qemu/tests/test-xm-mclk.py [--qemu PATH]
"""
import argparse, os, sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(__file__))
from importlib import import_module
sns = import_module('test-xm-sensor')

SYS, PAD37 = 0x20000000, 0x10020000 + 37 * 4


def chip_id(q, dev):
    """SmartSens ID, 0x3107/0x3108, or None if nothing answers."""
    if not q.send(dev, sns.reg(0x3107, 2)):
        return None
    r = q.recv(dev, 2)
    return r and r[0] << 8 | r[1]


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

    q = sns.QTest(a.qemu, 'xm535,sensor-id=cb5c')
    ids = lambda: [chip_id(q, d) for d in (0x30, 0x32)]
    try:
        q.writel(SYS + 0x44, 0x0d2b0d2b)
        check(q.readl(SYS + 0x44) == 0, 'a write to the locked block is dropped')
        q.writel(SYS + 0x90, 0x5)
        check(q.readl(SYS + 0x90) == 0x5, '+0x90 takes a write while locked')
        q.writel(PAD37, 0x82)
        check(ids() == [None] * 2, 'pad muxed, no divider: no sensor answers')
        q.writel(SYS, 1)
        q.writel(SYS + 0x44, 0x0d2b0d2b)
        q.writel(SYS, 0)
        check(q.readl(SYS + 0x44) == 0x0d2b0d2b, 'unlocked, it is taken')
        check(ids() == [0xcb5c] * 2, 'pad and divider: both sensors answer')
        q.writel(PAD37, 0)
        check(ids() == [None] * 2, 'pad off again: no sensor answers')
    finally:
        q.close()

    q = sns.QTest(a.qemu, 'xm530v200')
    try:
        check(chip_id(q, 0x30) == 0xcb3a, 'XM530V200: answers unclocked')
    finally:
        q.close()
    fails += sns.failures       # QEMU's stderr
    print('FAILED' if fails else 'PASSED')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
