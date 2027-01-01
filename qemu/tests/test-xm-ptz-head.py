#!/usr/bin/env python3
"""XM535's pan/tilt head and the person the NN accelerator finds, under qtest.

The head (xm-ptz-head) turns by the coils on GPIO 80..87 as gpiostep.ko
drives them, and stops at the ends of its travel. With person-net=on, xm-nn
answers the XM535's person network with the block of xm-isp2's person colour in
the picture the guest gave it. OpenIPC/majestic#536 needs both: a lens that
turns, and a detector that sees what each lens sees.

    python3 qemu/tests/test-xm-ptz-head.py [--qemu PATH]
"""
import argparse, base64, json, math, os, socket, sys, tempfile, time

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(__file__))
from importlib import import_module
sns = import_module('test-xm-sensor')

PAD, NN, RAM = 0x10020000, 0x21500000, 0x81000000
SEQ = (1, 3, 2, 6, 4, 12, 8, 9)
PAN, TILT = (80, 81, 82, 83), (87, 86, 85, 84)
W, H, PITCH, CELLS_H = 640, 224, 48, 14


class Qmp:
    def __init__(self, path):
        for _ in range(100):
            if os.path.exists(path):
                break
            time.sleep(.05)
        self.s = socket.socket(socket.AF_UNIX)
        self.s.settimeout(20)
        self.s.connect(path)
        self.f = self.s.makefile('rw')
        self.f.readline()
        self('qmp_capabilities')

    def __call__(self, name, **args):
        self.f.write(json.dumps({'execute': name, 'arguments': args}) + '\n')
        self.f.flush()
        while True:
            r = json.loads(self.f.readline())
            if 'error' in r:
                raise RuntimeError(r['error'])
            if 'return' in r:
                return r['return']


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

    def coils(q, pads, bits):
        for i, p in enumerate(pads):
            q.writel(PAD + p * 4, 0x400 | (bits >> i & 1) << 11)
        q.cmd('clock_step 100000')

    def turn(q, pads, steps):
        """steps whole steps, eight half steps each, then the coils off"""
        for _ in range(abs(steps)):
            for i in range(1, 9):
                coils(q, pads, SEQ[(i if steps > 0 else -i) % 8])
        coils(q, pads, 0)

    def write(q, at, data):
        q.cmd('b64write 0x%x 0x%x %s' % (at, len(data),
                                         base64.b64encode(data).decode()))

    def read(q, at, n):
        return base64.b64decode(q.cmd('b64read 0x%x 0x%x' % (at, n)).split()[1])

    with tempfile.TemporaryDirectory() as tmp:
        q = sns.QTest(a.qemu, 'xm535', ['-global', 'xm-nn.person-net=on',
                      '-qmp', 'unix:%s/qmp,server,nowait' % tmp])
        try:
            qmp = Qmp(tmp + '/qmp')

            def pos():
                return [qmp('qom-get', path='/machine/ptz-head', property=p)
                        for p in ('pan', 'tilt')]
            coils(q, PAN, SEQ[0])
            coils(q, TILT, SEQ[0])
            for p in ('pan', 'tilt'):
                qmp('qom-set', path='/machine/ptz-head', property=p, value=80)
            turn(q, PAN, 5)
            check(pos() == [120, 80], 'pan forward 5 steps: right, tilt still')
            turn(q, TILT, -3)
            check(pos() == [120, 56], 'tilt back 3 steps: down, pan still')
            turn(q, TILT, -10)
            check(pos() == [120, 0], 'the bottom stop holds')
            turn(q, TILT, 2)
            check(pos() == [120, 16], 'and it leaves the stop at once')
            qmp('qom-set', path='/machine/ptz-head', property='pan',
                value=377 * 8 - 8)
            turn(q, PAN, 4)
            check(pos()[0] == 377 * 8, 'the right stop holds')
            qmp('qom-set', path='/machine/ptz-head', property='pan', value=80)
            coils(q, PAN, SEQ[1])       # two coils on
            at = pos()[0]
            qmp('system_reset')
            q.readl(PAD)
            q.cmd('clock_step 100000')
            check(pos()[0] == at, 'a reset lets the coils go, not the head')

            # the person network: two commands, their images as the model has them
            img, pic, box, cls = RAM, RAM + 0x10000, RAM + 0x40000, RAM + 0x50000
            plane = PITCH * CELLS_H

            def look(x0, y0, x1, y1, commands=(27, 8), reset=False):
                c = bytearray(b'\x80' * (W * H // 2))
                for y in range(y0, y1, 2):
                    for x in range(x0, x1, 2):
                        c[y // 2 * W + x:y // 2 * W + x + 2] = b'\x5a\xc8'
                for at in range(0, len(c), 4096):
                    write(q, pic + at, bytes(c[at:at + 4096]))
                write(q, img + 184, pic.to_bytes(4, 'little'))
                write(q, img + 0xCC0 + 75, box.to_bytes(4, 'little'))
                write(q, img + 0xE20 + 75, cls.to_bytes(4, 'little'))
                write(q, cls, bytes(plane))
                for layers in commands:
                    if reset and layers == 8:
                        qmp('system_reset')
                    q.writel(NN + 0x0C, layers)
                    q.writel(NN + 0x18, img)
                    q.writel(NN + 0x04, 1)
                    q.cmd('clock_step 2000000')
                    if not q.readl(NN + 0x08) & 1:
                        return 'not done'
                    q.writel(NN + 0x04, 4)
                score, dist = read(q, cls, plane), read(q, box, 4 * plane)
                hit = [i for i, v in enumerate(score) if v]
                if not hit:
                    return None
                i = hit[0]
                mx, my = (i % PITCH + .5) * 16, (i // PITCH + .5) * 16
                d = [math.exp((dist[k * plane + i] - 148) * .02417) * 16
                     for k in range(4)]
                return mx - d[0], my - d[1], mx + d[2], my + d[3]

            want = (120, 40, 220, 180)
            got = look(*want)
            check(isinstance(got, tuple) and
                  all(abs(g - w) < 4 for g, w in zip(got, want)),
                  'the person is found where the picture has it (%s)' % (got,))
            check(look(0, 0, 0, 0) is None, 'and nobody in a picture without')
            for want in ((600, 40, 640, 180), (120, 190, 220, 224)):
                got = look(*want)
                check(isinstance(got, tuple) and
                      all(abs(g - w) < 4 for g, w in zip(got, want)),
                      'cut by an edge, no wider than is seen (%s)' % (got,))
            check(look(630, 40, 640, 180) is None, 'a sliver is nobody')
            check(look(120, 40, 220, 180, (8,)) is None,
                  'a second command needs its own first')
            check(look(120, 40, 220, 180, reset=True) is None,
                  'and a reset forgets the first')
        finally:
            q.close()
    fails += sns.failures       # QEMU's stderr
    print('FAILED' if fails else 'PASSED')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
