#!/usr/bin/env python3
"""The DWC2 host port on a PHY that never reports VBUS valid
(dwc2-usb.no-vbus-valid, OpenIPC/firmware#3377): 100 ms after power-on the
core drops the port power and latches "overcurrent changed", unless
GOTGCTL's VBUS-valid override is set or HNP and SRP are both off.  Also the
port's power-off with a transfer waiting, and the cameras' GHWCFG2/4.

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
CONNSTS, ENA, OCACT, OCCHG = 1 << 0, 1 << 2, 1 << 4, 1 << 5
PRTRST, PWR = 1 << 8, 1 << 12
HCCHAR0, HCINT0 = BASE + 0x500, BASE + 0x508
HCTSIZ0, HCDMA0 = BASE + 0x510, BASE + 0x514
NAK, CHENA = 1 << 4, 1 << 31
GHWCFG2, GHWCFG4 = BASE + 0x48, BASE + 0x50
KBD = ('-device', 'usb-kbd,bus=usb-bus.0,port=1')
FAULT = KBD + ('-global', 'dwc2-usb.no-vbus-valid=on')


def wait_for_keys(q):
    """Enable the port and leave a transfer waiting on the keyboard, 15 ms
    after the power-on; whether it does wait."""
    q.writel(HPRT0, PWR)
    q.writel(HPRT0, PWR | PRTRST)
    q.writel(HPRT0, PWR)
    # device 0, IN endpoint 1, 8 bytes, as bulk: the core retries NAKs.
    # The keyboard has at most one report, so the second one waits.  Its
    # port=1 keeps QEMU from putting a hub, which always answers, there
    for _ in range(2):
        q.writel(HCINT0, 0xffffffff)
        q.writel(HCTSIZ0, 1 << 19 | 8)
        q.writel(HCDMA0, 0x80001000)
        q.writel(HCCHAR0, CHENA | 2 << 18 | 1 << 15 | 1 << 11 | 8)
        q.cmd('clock_step 5000000')
    q.writel(HCINT0, 0xffffffff)
    q.cmd('clock_step 5000000')
    return (q.readl(HPRT0) & ENA and q.readl(HCINT0) & NAK and
            q.readl(HCCHAR0) & CHENA)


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
            '-device', 'usb-kbd,bus=usb-bus.0,port=1', '-global',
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

    # an exemption taken away from a powered port starts the timeout
    q = QTest(a.qemu, 'xm535', FAULT)
    try:
        q.writel(GUSBCFG, 0x1408 | HNP_SRP)
        q.writel(GOTGCTL, OVERRIDE)
        q.writel(HPRT0, PWR)
        q.cmd('clock_step 300000000')
        q.writel(GOTGCTL, 0)
        q.cmd('clock_step 99000000')
        check(up(q.readl(HPRT0)), 'override removed at 300 ms: up 99 ms later')
        q.cmd('clock_step 2000000')
        check(not q.readl(HPRT0) & PWR, '... no power 101 ms later')
        q.writel(HPRT0, OCCHG)
        q.writel(GUSBCFG, 0x1408)
        q.writel(HPRT0, PWR)
        q.cmd('clock_step 300000000')
        check(up(q.readl(HPRT0)), 'HNP/SRP off: the port stays up')
        q.writel(GUSBCFG, 0x1408 | HNP_SRP)
        q.cmd('clock_step 101000000')
        check(not q.readl(HPRT0) & PWR, '... HNP/SRP turned on: no power after 101 ms')
    finally:
        q.close()

    # a transfer still polling the keyboard when the power goes: none is
    # left to complete on the disabled port
    q = QTest(a.qemu, 'xm535', FAULT)
    try:
        q.writel(GUSBCFG, 0x1408 | HNP_SRP)
        check(wait_for_keys(q), 'a transfer waits for the keyboard')
        q.cmd('clock_step 86000000')
        check(not q.readl(HPRT0) & PWR, '... no power at 101 ms')
        q.writel(HCINT0, 0xffffffff)
        q.cmd('clock_step 50000000')
        check(not q.readl(HCINT0), '... and it does not run on the dead port')
    finally:
        q.close()

    # the guest's own power-off, as when the host driver is unloaded, with
    # the same transfer waiting: QEMU used to die on it
    q = QTest(a.qemu, 'xm535', KBD)
    try:
        check(wait_for_keys(q),
              'VBUS valid: a transfer waits for the keyboard')
        q.writel(HPRT0, 0)
        q.writel(HCINT0, 0xffffffff)
        q.cmd('clock_step 50000000')
        check(not q.readl(HPRT0) & (PWR | ENA) and not q.readl(HCINT0),
              '... and does not run once the guest powers the port off')
    finally:
        q.close()

    # the core as read on an XM535D1 and an XM530V200
    for machine in 'xm535', 'xm530v200':
        q = QTest(a.qemu, machine)
        try:
            check((q.readl(GHWCFG2), q.readl(GHWCFG4)) ==
                  (0x228ea150, 0xd3f08020), machine + ': GHWCFG2 and GHWCFG4')
        finally:
            q.close()
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
