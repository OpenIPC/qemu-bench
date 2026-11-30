#!/usr/bin/env python3
"""Hi3520DV200 SP804 clock select -- SC_CTRL TIMERENxOV.

Out of reset the Hi3520D timers count the 3 MHz reference.  U-Boot's
timer_init() sets SC_CTRL bits 16/18/20 (TIMEREN0OV..2OV) to move timers
0-2 to the bus clock, and the vendor 3.0.8 kernel takes that for granted.
An OpenIPC U-Boot that skipped it left a real board at 36259 BogoMIPS with
time ~27x slow (OpenIPC/u-boot#226).  The twin used to clock the timers at
the bus rate whatever SC_CTRL said, so it could not show that.

This drives the timers under qtest (no guest, so no -kernel preset) and
checks the count rate follows SC_CTRL, per timer, through the prescaler and
across a SC_SYSRES reset; and that a machine without a reference clock
ignores the bits.

    python3 qemu/tests/test-hisi-timer-clk-sel.py [--qemu PATH]
"""
import argparse
import os
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(__file__))
from qtest_harness import QTest  # noqa: E402

SC_CTRL = 0x20050000
SC_SYSRES = 0x20050004
TIMER01 = 0x20000000            # SP804: timer 0 at +0x00, timer 1 at +0x20
TIMER23 = 0x20010000
LOAD, VALUE, CONTROL = 0x00, 0x04, 0x08
REF, BUS = 3000000, 99000000    # Hz: reference, hi3520dv200 timer_freq
CTRL_32BIT_EN = 0x82            # enable | 32-bit, free-running, prescale 1
CTRL_32BIT_EN_DIV16 = 0x86      # same, prescale /16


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

    def near(got, want):
        return abs(got - want) < want * 0.02     # ptimer rounding

    q = QTest(a.qemu, 'hi3520dv200')
    try:
        def start(base, ctrl=CTRL_32BIT_EN):
            q.writel(base + CONTROL, 0)
            q.writel(base + LOAD, 0xFFFFFFFF)
            q.writel(base + CONTROL, ctrl)

        def rate(base, secs=0.01):
            v0 = q.readl(base + VALUE)
            q.cmd('clock_step %d' % int(secs * 1e9))
            return int((v0 - q.readl(base + VALUE)) / secs)

        timers = [(n, (TIMER01, TIMER23)[n // 2] + 0x20 * (n % 2))
                  for n in range(4)]

        check(q.readl(SC_CTRL) & 0x550000 == 0,
              'power-on SC_CTRL TIMEREN0OV..3OV clear')
        for n, base in timers:
            start(base)
            r = rate(base)
            check(near(r, REF), 'timer%d at power-on: %d Hz (3 MHz)' % (n, r))

        q.writel(SC_CTRL, q.readl(SC_CTRL) | (1 << 16))
        r = rate(timers[0][1])
        check(near(r, BUS), 'TIMEREN0OV set: timer0 %d Hz (bus clock)' % r)
        r = rate(timers[1][1])
        check(near(r, REF), 'TIMEREN0OV set: timer1 still %d Hz' % r)

        q.writel(SC_CTRL, q.readl(SC_CTRL) | (1 << 18) | (1 << 20))
        for n, base in timers[1:3]:
            r = rate(base)
            check(near(r, BUS), 'U-Boot bits 16/18/20: timer%d %d Hz' % (n, r))
        r = rate(timers[3][1])
        check(near(r, REF), 'timer3 (bit 22 clear) stays %d Hz' % r)

        start(timers[0][1], CTRL_32BIT_EN_DIV16)
        r = rate(timers[0][1])
        check(near(r, BUS // 16), 'prescale /16 on the bus clock: %d Hz' % r)

        q.writel(SC_CTRL, q.readl(SC_CTRL) & ~(1 << 18))
        r = rate(timers[1][1])
        check(near(r, REF), 'TIMEREN1OV cleared: timer1 back to %d Hz' % r)

        q.writel(SC_SYSRES, 1)
        check(q.readl(SC_CTRL) & 0x550000 == 0,
              'SC_SYSRES: TIMEREN bits back to power-on (clear)')
        start(timers[2][1])
        r = rate(timers[2][1])
        check(near(r, REF), 'after SC_SYSRES: timer2 %d Hz (3 MHz)' % r)
    finally:
        q.close()

    # A machine with no ref-freq keeps its fixed timer clock.
    q = QTest(a.qemu, 'hi3536dv100')
    try:
        base = 0x12000000
        q.writel(base + CONTROL, 0)
        q.writel(base + LOAD, 0xFFFFFFFF)
        q.writel(base + CONTROL, CTRL_32BIT_EN)
        v0 = q.readl(base + VALUE)
        q.cmd('clock_step %d' % int(0.01 * 1e9))
        before = (v0 - q.readl(base + VALUE)) * 100
        q.writel(0x12050000, q.readl(0x12050000) ^ (1 << 16))
        v0 = q.readl(base + VALUE)
        q.cmd('clock_step %d' % int(0.01 * 1e9))
        after = (v0 - q.readl(base + VALUE)) * 100
        check(before > 0 and near(after, before),
              'hi3536dv100 (no ref-freq): SC_CTRL bit 16 leaves %d Hz alone'
              % before)
    finally:
        q.close()

    print('=== %s: hi3520dv200 timer clock select (SC_CTRL TIMERENxOV) ===' %
          ('PASS' if not fails else 'FAIL'))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
