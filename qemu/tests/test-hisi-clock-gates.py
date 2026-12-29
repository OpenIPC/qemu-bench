#!/usr/bin/env python3
"""hisi-crg clock gates: a block whose clock is off stops answering.

Linux's clk_disable_unused() turned the OTP clock of hi3516ev300 off under the
vendor's open_sys.ko and the camera hung (OpenIPC/firmware#3399), while this
emulator booted the same image: the CRG was a plain register file, and its
gates started off, so Linux did not even have one to turn off.  Checked here,
against what devmem showed on a camera:

  - boot state: OTP, KLAD, TRNG and RSA run after U-Boot, SPAcc does not;
  - gated: the TRNG and SPAcc read 0, and a write to SPAcc is lost;
  - clocked again: the TRNG gives random words;
  - warn / off: the access is served, with and without a report;
  - a gated block is reported once per turn-off, naming the gate;
  - stall: a guest that reads the OTP with its clock off never runs the next
    instruction, takes no interrupt meanwhile, and a system reset, which puts
    the gate back, brings it up again.

    python3 qemu/tests/test-hisi-clock-gates.py [--qemu Q]
"""
import argparse, json, os, socket, struct, sys, tempfile, time, subprocess

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from qtest_harness import QTest  # noqa: E402

MACHINE = 'hi3516ev300'
CRG = 0x12010000
CRYPTO, OTPGATE = CRG + 0x1a0, CRG + 0x1bc
TRNG, SPACC, OTP = 0x10080204, 0x10050010, 0x100a0000
RAM = 0x40000000
fails = []


def check(cond, what):
    print('%s  %s' % ('ok  ' if cond else 'FAIL', what))
    if not cond:
        fails.append(what)


def registers(qemu):
    for mode in ('silicon', 'warn', 'off'):
        qt = QTest(qemu, '%s,clock-gating=%s' % (MACHINE, mode))
        try:
            if mode == 'silicon':
                check(qt.readl(CRYPTO) == 0x2a and qt.readl(OTPGATE) == 0x2,
                      'boot state is the camera\'s (0x2a, 0x2)')
            words = {qt.readl(TRNG) for _ in range(8)}
            check(len(words) > 1, '%s: TRNG runs after boot' % mode)
            qt.writel(CRYPTO, 0)
            words = {qt.readl(TRNG) for _ in range(8)}
            if mode == 'silicon':
                check(words == {0}, 'silicon: gated TRNG reads 0')
                qt.writel(SPACC, 0x1234)
                check(qt.readl(SPACC) == 0, 'silicon: gated SPAcc reads 0')
                check(qt.readl(OTP) == 0, 'OTP answers, its gate is on')
            else:
                check(len(words) > 1, '%s: gated TRNG is served' % mode)
                qt.writel(CRG + 0x144, 0xa)     # another register
                qt.readl(TRNG)
            qt.writel(CRYPTO, 0x2a)
            words = {qt.readl(TRNG) for _ in range(8)}
            check(len(words) > 1, '%s: TRNG runs again' % mode)
            if mode == 'warn':
                qt.writel(CRYPTO, 0)
                qt.readl(TRNG)
        finally:
            qt.close()
        n = qt.err.count('of trng at')
        # warn turned it off twice, with a write to another gate in between
        check(n == {'silicon': 1, 'warn': 2, 'off': 0}[mode],
              '%s: gated TRNG reported %d time(s)' % (mode, n))


def movw(rd, v):
    return 0xe3000000 | (v >> 12 & 0xf) << 16 | rd << 12 | v & 0xfff


def movt(rd, v):
    return movw(rd, v) | 0x00400000


def load(rd, v):
    return [movw(rd, v & 0xffff), movt(rd, v >> 16)]


def stall(qemu, gate_on):
    """boot count at RAM+0x100000, progress mark at +4"""
    mark = RAM + 0x100000
    code = load(0, mark) + [
        0xe5901000,                     # ldr r1, [r0]
        0xe2811001,                     # add r1, r1, #1
        0xe5801000]                     # str r1, [r0]
    code += load(2, OTPGATE)
    if not gate_on:
        code += [0xe3a03000, 0xe5823000]    # mov r3, #0; str r3, [r2]
    code += load(4, OTP) + [
        0xe5945000,                     # ldr r5, [r4]
        0xe3a06001,                     # mov r6, #1
        0xe5806004,                     # str r6, [r0, #4]
        0xeafffffe]                     # b .
    with tempfile.TemporaryDirectory() as d:
        img, sock = os.path.join(d, 'g.bin'), os.path.join(d, 'qmp')
        open(img, 'wb').write(struct.pack('<%dI' % len(code), *code))
        p = subprocess.Popen(
            [qemu, '-M', MACHINE, '-display', 'none', '-serial', 'null',
             '-S', '-qmp', 'unix:%s,server=on,wait=off' % sock,
             '-kernel', img], stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE, text=True)
        try:
            s = socket.socket(socket.AF_UNIX)
            for _ in range(200):
                try:
                    s.connect(sock)
                    break
                except OSError:
                    time.sleep(0.05)
            f = s.makefile('rw', buffering=1)
            f.readline()

            def qmp(cmd, **a):
                f.write(json.dumps({'execute': cmd, 'arguments': a}) + '\n')
                while True:
                    r = json.loads(f.readline())
                    if 'error' in r:
                        raise RuntimeError(r['error'])
                    if 'return' in r:
                        return r['return']

            def words():
                r = qmp('human-monitor-command',
                        **{'command-line': 'xp /2wx 0x%x' % mark})
                return [int(x, 16) for x in r.split(':')[1].split()]

            qmp('qmp_capabilities')
            qmp('cont')
            time.sleep(1.5)
            first = words()
            qmp('system_reset')
            time.sleep(1.5)
            return first, words()
        finally:
            p.kill()
            err = p.communicate()[1]
            stall.err = err


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default='qemu-src/build/qemu-system-arm')
    a = ap.parse_args()
    registers(a.qemu)

    first, second = stall(a.qemu, True)
    check(first == [1, 1], 'OTP clock on: the read returns %s' % first)
    first, second = stall(a.qemu, False)
    check(first == [1, 0], 'OTP clock off: the CPU stops at the read %s' % first)
    check(second[0] == 2, 'a system reset starts it again %s' % second)
    check('read of otp at 0x100a0000' in stall.err and
          'CPU hangs' in stall.err, 'the hang is reported')
    print('%d failure(s)' % len(fails))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
