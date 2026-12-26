#!/usr/bin/env python3
"""The DWC2 host port on a PHY that never reports VBUS valid
(dwc2-usb.no-vbus-valid, OpenIPC/firmware#3377): 100 ms after power-on the
core drops the port power and latches "overcurrent changed", unless
GOTGCTL's VBUS-valid override is set or HNP and SRP are both off.

No guest: QEMU runs under qtest and this script writes the registers.

    python3 qemu/tests/test-xm-dwc2-vbus.py [--qemu PATH]
"""
import argparse, os, sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(__file__))
from qtest_harness import QTest  # noqa: E402

BASE = 0x50300000                       # -M xm535's USB host
GOTGCTL, GUSBCFG, HPRT0 = BASE, BASE + 0x0c, BASE + 0x440
OVERRIDE = 0xc                          # GOTGCTL: enable, value
HNP_SRP = 0x300                         # GUSBCFG
CONNSTS, OCACT, OCCHG, PWR = 1 << 0, 1 << 4, 1 << 5, 1 << 12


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

    def port(fault, caps, override):
        """HPRT0 99 ms and 101 ms after the port is powered."""
        q = QTest(a.qemu, 'xm535', (
            '-device', 'usb-kbd,bus=usb-bus.0', '-global',
            'dwc2-usb.no-vbus-valid=' + ('on' if fault else 'off')))
        try:
            q.writel(GUSBCFG, 0x1408 | (HNP_SRP if caps else 0))
            q.writel(GOTGCTL, OVERRIDE if override else 0)
            q.writel(HPRT0, 0)
            q.writel(HPRT0, PWR)
            q.cmd('clock_step 99000000')
            before = q.readl(HPRT0)
            q.cmd('clock_step 2000000')
            return before, q.readl(HPRT0)
        finally:
            q.close()

    up = lambda v: v & PWR and v & CONNSTS and not v & OCCHG

    before, after = port(True, True, False)
    check(up(before), 'no VBUS, HNP/SRP on: the port is up at 99 ms')
    check(not after & (PWR | CONNSTS), '... and has no power at 101 ms')
    check(after & OCCHG and not after & OCACT,
          '... overcurrent changed is latched, active is not')
    check(up(port(True, True, True)[1]),
          'no VBUS, HNP/SRP on, GOTGCTL override: the port stays up')
    check(up(port(True, False, False)[1]),
          'no VBUS, HNP/SRP off: the port stays up')
    check(up(port(False, True, False)[1]),
          'VBUS valid (default), HNP/SRP on: the port stays up')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
