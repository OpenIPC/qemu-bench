#!/usr/bin/env python3
"""QTest for nvt-vcap316, the NA51103 (nt98331 / nt98332) capture block, at
0x2_F0700000 on SPI 4, driven the way vcap316_common.ko / open_vcap316 do:

  - the sync-timer tick: 0x664C bit 16 every (0x6468 + 1) / 12 MHz, the
    interrupt once 0x654C bit 16 is unmasked, held by 0x6400 bit 3,
    write-1-to-clear;
  - the timestamp timer 0x6704: preset by 0x645C, 12 MHz / (0x6458 + 1);
  - 0x6404: single fire reads back 0, the DMA stop requests are answered;
  - the link list: a frame fired by turning the parked NULL slot into a
    NEXT_CMD, its normal table (STATUS0, STATUS1, UPDATEs of the DMA
    registers and the SUBCH halfword) chained through an update table to a
    NEXT_LLI; LL_CUR / LL_NEXT as the driver's busy test reads them; the
    frame's pattern in DDR (YUV422 with a line skip; YUV420 with the CbCr
    plane at UVOFS, on an odd path); the status words written back and
    0x663C; the next NULL parks the path;
  - a path stopped through 0x6410 drops the frame it has in flight;
  - border extension: EXT_V / EXT_H and the palette colour around it;
  - motion detection: the moving square in the frame, the EVT map of the
    MBs it covers now and covered before, the GAU trailer, STATUS1's MD
    bits, 0x6630 / 0x6634, a 0x643C restart; tamper=on.

The same on NA51068 (nt98323 / nt98321, na51068=on: 0xF9D00000, SPI 5,
channels 0x280 apart, the blocks from the source crop on 0x40 higher,
LL_CUR / LL_NEXT at +0x260 / +0x268, 16 mask windows in the capability).

    python3 qemu/tests/test-nvt-vcap316.py [--qemu PATH] [--qemu-arm PATH]
"""
import argparse, os, struct, sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(__file__))
from qtest_harness import QTest  # noqa: E402

V = 0x2F0700000
GICD = 0x2FFF01000
SPI = 4
STRIDE = 0x240
NA68 = False


def na51068(on):
    """Switch the globals to NA51068's nt98321/nt98323 (or back)."""
    global V, GICD, SPI, STRIDE, NA68
    NA68 = on
    V, GICD, SPI, STRIDE = ((0xF9D00000, 0xF9C01000, 5, 0x280) if on else
                            (0x2F0700000, 0x2FFF01000, 4, 0x240))


def L(off):
    """A channel register's offset, given NA51103's, in this chip's block."""
    if not NA68:
        return off
    if 0x230 <= off < 0x240:
        return off + 0x30                   # LL_CUR / LL_NEXT
    return off + 0x40 if off >= 0x68 else off
LLI = 0x10000
FRAME_NS = 40000000             # the default 25 fps
BUF = 0x02000000

failures = 0


def check(name, got, want):
    global failures
    ok = got == want
    print('  %s %s' % ('ok  ' if ok else 'FAIL', name))
    if not ok:
        print('       got  %r\n       want %r' % (got, want))
        failures += 1


def ctrl_reg(op, ch, be, off):
    return op << 29 | ch << 24 | be << 20 | off


def ctrl_ptr(op, ch, p, target):
    return op << 29 | ch << 24 | p << 22 | target


class Vcap:
    def __init__(self, qt):
        self.qt = qt

    def r(self, off):
        return self.qt.readl(V + off)

    def w(self, off, v):
        self.qt.writel(V + off, v)

    def rw16(self, off):
        return int(self.qt.cmd('readw 0x%x' % (V + off)).split()[1], 16)

    def ww16(self, off, v):
        self.qt.cmd('writew 0x%x 0x%x' % (V + off, v))

    def slot(self, s, data, ctrl):
        self.w(LLI + s * 8, data)
        self.w(LLI + s * 8 + 4, ctrl)

    def rslot(self, s):
        return self.r(LLI + s * 8), self.r(LLI + s * 8 + 4)

    def step(self, ns):
        self.qt.cmd('clock_step %d' % ns)

    def pending(self):
        n = 32 + SPI
        return bool(self.qt.readl(GICD + 0x200 + n // 32 * 4) & 1 << n % 32)

    def step_until(self, cond, limit_ns=4 * FRAME_NS, quantum=1000000):
        t = 0
        while not cond() and t < limit_ns:
            self.step(quantum)
            t += quantum
        return cond()


def test_tick_and_timers(v):
    print('nvt-vcap316: sync tick, timestamp, GCTRL1')
    qt = v.qt
    n = 32 + SPI
    qt.writel(GICD + 0x100 + n // 32 * 4, 1 << n % 32)
    v.w(0x6400, 0x8)                       # timers held
    v.w(0x6458, 11999)                     # 1 kHz timestamp
    v.w(0x6468, 133332)                    # 90 Hz sync tick
    v.w(0x654C, 0xFFFFFFFF)
    v.step(20000000)
    check('held: no tick', v.r(0x664C) & 1 << 16, 0)
    v.w(0x6400, 0)
    v.w(0x645C, 1000)
    v.step(12000000)
    check('tick: 0x664C bit 16 within 1/90 s', bool(v.r(0x664C) & 1 << 16), True)
    check('masked: SPI %d low' % SPI, v.pending(), False)
    v.w(0x654C, 0xFFFEFFFF)
    check('unmasked: SPI %d pending' % SPI, v.pending(), True)
    v.w(0x664C, 1 << 16)
    check('write 1 to clear drops it', (v.r(0x664C) & 1 << 16, v.pending()), (0, False))
    check('demux sync reads ready', v.r(0x664C) & 0xFF, 0xFF)
    v.w(0x654C, 0xFFFFFFFF)
    t = v.r(0x6704)
    check('timestamp counts ms from the preset', 1010 <= t <= 1014, True)
    # a divider or hold change keeps the count it has reached
    v.w(0x645C, 0)
    v.step(10000000)                       # 10 ms at 1 kHz
    v.w(0x6458, 5999)                      # 2 kHz from here
    check('divider change: the count goes on from where it was',
          v.r(0x6704), 10)
    v.step(10000000)
    check('then at the new rate', v.r(0x6704), 30)
    v.w(0x6400, 0x8)
    check('hold: the count stays where it got to', v.r(0x6704), 30)
    v.step(10000000)
    check('held for 10 ms', v.r(0x6704), 30)
    v.w(0x6400, 0)
    v.step(5000000)
    check('released: on from it', v.r(0x6704), 40)
    v.w(0x6458, 11999)
    v.w(0x6404, 1 << 28 | 1 << 24)
    check('single fire reads 0', v.r(0x6404), 1 << 24)
    v.w(0x6618, 0xFFFFFFFF)
    v.w(0x6404, 1 << 24 | 0x700)
    check('DMA stop requests answered', v.r(0x6618) & 0x40404, 0x40404)
    v.w(0x6618, 0x40404)
    v.w(0x6404, 0)
    check('capability', v.r(0x67DC), 0x00401044 if NA68 else 0x00400844)


def frame_list(v, ch, p, normal, upd, park, tail, addr, skip, uvofs, subch,
               w, h, addr1=None):
    """The driver's shape: normal table -> update table -> NEXT_LLI."""
    b = ch * STRIDE
    be = 0xC if p & 1 else 0x3
    half = lambda x: x << 16 if p & 1 else x
    v.slot(tail, 0, ctrl_reg(0, ch, be, b + p // 2 * 4))
    v.slot(normal + 0, 0, ctrl_ptr(1, ch, p, 0))
    v.slot(normal + 1, 0, ctrl_ptr(3, ch, p, 0))
    v.slot(normal + 2, addr, ctrl_reg(2, ch, 0xF, b + L(0x1B0) + p * 0x10))
    v.slot(normal + 3, addr if addr1 is None else addr1,
           ctrl_reg(2, ch, 0xF, b + L(0x1B4) + p * 0x10))
    v.slot(normal + 4, skip, ctrl_reg(2, ch, 0xF, b + L(0x1B8) + p * 0x10))
    v.slot(normal + 5, uvofs, ctrl_reg(2, ch, 0xF, b + L(0x1BC) + p * 0x10))
    v.slot(normal + 6, half(subch), ctrl_reg(2, ch, be, b + p // 2 * 4))
    v.slot(normal + 7, 0, ctrl_ptr(5, ch, p, LLI + upd * 8))
    v.slot(upd + 0, half(w), ctrl_reg(2, ch, be, b + L(0x18) + p // 2 * 4))
    v.slot(upd + 1, (w - 1) << 16, ctrl_reg(2, ch, 0xF, b + L(0x190) + p * 8))
    v.slot(upd + 2, (h - 1) << 16, ctrl_reg(2, ch, 0xF, b + L(0x194) + p * 8))
    v.slot(upd + 3, 0, ctrl_ptr(4, ch, p, LLI + tail * 8))
    # fire
    v.slot(park, 0, ctrl_ptr(5, ch, p, LLI + normal * 8))


def test_lli(v):
    print('nvt-vcap316: link list, YUV422 / YUV420 frames, status write-back')
    ch = 1                                  # VI0 ch1: B = the stride
    b = ch * STRIDE
    W, H, SKIP = 64, 8, 16
    # VI0 ch1: progressive, 320x240
    v.w(0x6010, 1 << 4 | 1)
    v.w(0x6014, 240 << 16 | 320)
    v.w(0x645C, 5000)
    for p in (0, 1):
        v.slot(0x40 + p, 0, ctrl_reg(0, ch, 0xC if p else 0x3, b))
        v.ww16(b + L(0x238) + p * 2, (0x40 + p) * 8)
        v.ww16(b + L(0x230) + p * 2, (0x40 + p) * 8)
    v.qt.write(BUF, b'\xee' * 0x8000)
    v.w(0x6408, 1 << ch)
    v.w(0x6404, 1 << 24)

    # path 0: YUV422 64x8, 16 bytes skipped after each line
    frame_list(v, ch, 0, 0x00, 0x80, 0x40, 0x42, BUF, SKIP, 0, 0x0002, W, H)
    loaded = v.step_until(lambda: v.rw16(b + L(0x238)) == 0x42 * 8)
    check('loaded: LL_NEXT = the new NULL, LL_CUR = the fired slot',
          (loaded, v.rw16(b + L(0x230))), (True, 0x40 * 8))
    check('busy: SUBCH bit 1', v.rw16(b) & 2, 2)
    check('the update table ran: DMA_W, TC', (v.r(b + L(0x18)) & 0xFFFF,
          v.r(b + L(0x190)), v.r(b + L(0x194))), (W, (W - 1) << 16, (H - 1) << 16))
    check('nothing written before the frame ends', v.qt.read(BUF, 4), b'\xee' * 4)
    v.w(0x663C, 0xFFFFFFFF)
    done = v.step_until(lambda: bool(v.r(0x663C) & 1 << ch))
    check('frame end: 0x663C bit ch', done, True)
    s0, s1 = v.rslot(0x00), v.rslot(0x01)
    check('STATUS0: ready, frame mode, ch/path, measured width',
          (s0[0] & 0x21, s0[1] >> 22, s0[1] & 0x1FFF), (0x21, 1 << 7 | ch << 2 | 0, 320))
    check('STATUS1: the timestamp, DMA done, ch/path, measured height',
          (5000 < s1[0] < 5200, (s1[1] >> 14) & 3, s1[1] >> 22, s1[1] & 0x1FFF),
          (True, 3, 3 << 7 | ch << 2 | 0, 240))
    cr = (s0[0] >> 16) & 0xFF
    want = bytearray()
    for y in range(H):
        for x in range(0, W, 2):
            want += bytes([0x40 + ch * 8, (x + y) & 0xFF, cr, (x + 1 + y) & 0xFF])
        want += b'\xee' * SKIP
    got = v.qt.read(BUF, len(want))
    check('YUV422 UYVY pattern, line pitch 2 * w + skip', got == bytes(want), True)
    check('nothing past the last line', v.qt.read(BUF + len(want), 4), b'\xee' * 4)
    v.step_until(lambda: v.rw16(b) & 2 == 0)
    check('parked: SUBCH cleared by the NULL, LL_CUR == LL_NEXT',
          (v.rw16(b) & 2, v.rw16(b + L(0x230)), v.rw16(b + L(0x238))), (0, 0x42 * 8, 0x42 * 8))

    # path 1 (the odd halfwords): YUV420 32x4, CbCr at UVOFS
    Y420 = BUF + 0x4000
    frame_list(v, ch, 1, 0x08, 0x90, 0x41, 0x43, Y420, 0, 0x100, 0x0802, 32, 4)
    v.w(0x663C, 0xFFFFFFFF)
    v.step_until(lambda: v.rw16(b + L(0x23A)) == 0x43 * 8)
    check('odd path: its SUBCH halfword', v.rw16(b + 2), 0x0802)
    v.step_until(lambda: v.r(0x663C) & 1 << ch)
    s0 = v.rslot(0x08)
    cr = (s0[0] >> 16) & 0xFF
    y = v.qt.read(Y420, 32 * 4)
    check('YUV420 Y plane', y, bytes((x + l) & 0xFF for l in range(4) for x in range(32)))
    check('YUV420 CbCr plane at UVOFS, h / 2 lines',
          v.qt.read(Y420 + 0x100, 64), bytes([0x40 + ch * 8 + 2, cr] * 32))
    check('STATUS0 of path 1', s0[1] >> 22, 1 << 7 | ch << 2 | 1)

    # path 2: YUV422 16x4 with a border: 2 left, 4 right, 1 top, 2 bottom, palette 3
    v.w(0x6300 + 3 * 4, 0x30201F)
    v.w(b + L(0x200) + 2 * 8, 3 | 1 << 16 | 2 << 24)
    v.w(b + L(0x204) + 2 * 8, 2 | 4 << 16)
    BRD = BUF + 0x6000
    v.qt.write(BRD, b'\xee' * 0x400)
    v.slot(0x60, 0, ctrl_reg(0, ch, 0x3, b + 4))
    v.ww16(b + L(0x238) + 4, 0x60 * 8)
    frame_list(v, ch, 2, 0x20, 0xC0, 0x60, 0x61, BRD, 0, 0, 0x0002 | 1 << 14, 22, 4)
    v.w(0x663C, 0xFFFFFFFF)                  # DMA_W 22 = 2 + 16 + 4
    v.step_until(lambda: bool(v.r(0x663C) & 1 << ch))
    cr = (v.rslot(0x20)[0] >> 16) & 0xFF
    want = bytearray()
    for y in range(1 + 4 + 2):
        for x in range(0, 22, 2):
            px = []
            for xx in (x, x + 1):
                if y < 1 or y >= 5 or xx < 2 or xx >= 18:
                    px.append(None)
                else:
                    px.append((xx - 2 + y - 1) & 0xFF)
            if px[0] is None:
                want += bytes([0x20, 0x1F, 0x30, 0x1F if px[1] is None else px[1]])
            else:
                want += bytes([0x40 + ch * 8 + 4, px[0], cr, 0x1F if px[1] is None else px[1]])
    check('border: palette colour around the pattern, 7 lines of 22',
          v.qt.read(BRD, len(want)) == bytes(want), True)
    check('nothing past it', v.qt.read(BRD + len(want), 4), b'\xee' * 4)

    # a stopped path drops its frame
    v.qt.write(BUF, b'\xee' * 0x100)
    frame_list(v, ch, 0, 0x10, 0xA0, 0x42, 0x44, BUF, 0, 0, 0x0002, W, H)
    v.step_until(lambda: v.rw16(b + L(0x238)) == 0x44 * 8)
    v.w(0x6410, 0xF << 4)                   # ch 1: bits 7:4
    v.w(0x6410, 0)
    v.w(0x663C, 0xFFFFFFFF)
    v.step(2 * FRAME_NS)
    check('stopped: no frame written, no frame end',
          (v.qt.read(BUF, 4), v.r(0x663C) & 1 << ch, v.rslot(0x10)[0] & 1),
          (b'\xee' * 4, 0, 0))

    # an odd width (5): two whole pairs, then the last pixel's Cb and Y;
    # 2 * w bytes a line, nothing past them
    ODD = BUF + 0x7000
    v.qt.write(ODD, b'\xee' * 0x100)
    frame_list(v, ch, 0, 0x28, 0xD0, 0x44, 0x45, ODD, 6, 0, 0x0002, 5, 3)
    v.w(0x663C, 0xFFFFFFFF)
    v.step_until(lambda: v.rw16(b + L(0x238)) == 0x45 * 8)
    v.step_until(lambda: bool(v.r(0x663C) & 1 << ch))
    cr = (v.rslot(0x28)[0] >> 16) & 0xFF
    cb = 0x40 + ch * 8
    want = b''.join(bytes([cb, y, cr, 1 + y, cb, 2 + y, cr, 3 + y, cb, 4 + y]) +
                    b'\xee' * 6 for y in range(3))
    check('odd width YUV422: w * 2 bytes a line, the last pair cut',
          v.qt.read(ODD, len(want) + 4), want + b'\xee' * 4)

    # interlaced YUV420 with a top border: field f's CbCr row y is its luma
    # rows 2y and 2y + 1, frame lines 4y + f, so field 1's first CbCr row
    # is border, like its first luma row (frame line 1)
    v.w(0x6010, 1)                          # VI0 ch1 interlaced
    v.w(b + L(0x200) + 3 * 8, 3 | 1 << 16)     # palette 3, a line on top
    v.w(b + L(0x204) + 3 * 8, 0)
    F0, F1 = BUF + 0x7400, BUF + 0x7800
    v.qt.write(F0, b'\xee' * 0x800)
    v.slot(0x62, 0, ctrl_reg(0, ch, 0xC, b + 4))
    v.ww16(b + L(0x238) + 6, 0x62 * 8)
    frame_list(v, ch, 3, 0x30, 0xE0, 0x62, 0x63, F0, 0, 0x80,
               0x0802 | 1 << 14, 8, 4, addr1=F1)
    v.w(0x663C, 0xFFFFFFFF)
    v.step_until(lambda: v.rw16(b + L(0x23E)) == 0x63 * 8)
    v.step_until(lambda: bool(v.r(0x663C) & 1 << ch))
    v.w(0x6010, 1 << 4 | 1)
    cr = (v.rslot(0x30)[0] >> 16) & 0xFF
    cb = 0x40 + ch * 8 + 6
    for f, a in ((0, F0), (1, F1)):
        check('interlaced field %d: luma rows 0, 1 (frame lines %d, %d)'
              % (f, f, 2 + f),
              v.qt.read(a, 16), b'\x1f' * 8 + bytes(x + f for x in range(8)))
        check('interlaced field %d: CbCr row 0 the border, row 1 the picture'
              % f, v.qt.read(a + 0x80, 16),
              b'\x20\x30' * 4 + bytes([cb, cr]) * 4)

    # 0x6414 stops channels 8..15: ch 12's frame dropped, ch 4's not
    A = {4: BUF + 0x8000, 12: BUF + 0x9000}
    for n, c in enumerate((4, 12)):
        cfg = 0x6000 + c // 4 * 0x28 + 8 + c % 4 * 8
        v.w(cfg, 1 << 4 | 1)
        v.w(cfg + 4, 240 << 16 | 320)
        v.slot(0x120 + 2 * n, 0, ctrl_reg(0, c, 0x3, c * STRIDE))
        v.ww16(c * STRIDE + L(0x238), (0x120 + 2 * n) * 8)
        v.ww16(c * STRIDE + L(0x230), (0x120 + 2 * n) * 8)
        v.qt.write(A[c], b'\xee' * 0x100)
    v.w(0x6408, 1 << ch | 1 << 4 | 1 << 12)
    for n, c in enumerate((4, 12)):
        frame_list(v, c, 0, 0x100 + 8 * n, 0x110 + 8 * n, 0x120 + 2 * n,
                   0x121 + 2 * n, A[c], 0, 0, 0x0002, 16, 2)
    v.step_until(lambda: v.rw16(12 * STRIDE + L(0x238)) == 0x123 * 8)
    check('ch 4 and ch 12 both in flight',
          (v.rw16(4 * STRIDE) & 2, v.rw16(12 * STRIDE) & 2), (2, 2))
    v.w(0x6414, 1 << 16)                    # ch 12 = 8 + 4: bits 19:16
    v.w(0x6414, 0)
    v.w(0x663C, 0xFFFFFFFF)
    v.step(2 * FRAME_NS)
    check('0x6414 bit 16: ch 12 dropped, ch 4 written',
          (v.qt.read(A[12], 4), v.r(0x663C) >> 12 & 1,
           v.qt.read(A[4], 1) != b'\xee', v.r(0x663C) >> 4 & 1),
          (b'\xee' * 4, 0, True, 1))
    v.w(0x6408, 1 << ch)


def sq_mbs(n, xn, yn, sz):
    x0 = 16 + (n % 8) * 32
    return {(x, y) for y in range(yn) for x in range(xn)
            if x * sz < x0 + 32 and x * sz + sz > x0 and y * sz < 48 and y * sz + sz > 16}


def evt_map(v, addr, xn, yn):
    got = set()
    for y in range(yn):
        row = v.qt.read(addr + y * 64, 64)
        for x in range(xn):
            if (row[x // 4] >> (x % 4 * 2)) & 3 == 3:
                got.add((x, y))
            elif (row[x // 4] >> (x % 4 * 2)) & 3:
                got.add(('odd', x, y))
    return got


def test_md(v, tamper):
    print('nvt-vcap316: motion detection%s' % (' (tamper=on)' if tamper else ''))
    ch = 2
    b = ch * STRIDE
    EVT, GAU, FRM = BUF + 0x10000, BUF + 0x20000, BUF + 0x30000
    XN, YN, SZ = 20, 15, 16
    v.w(0x6018, 1 << 4 | 1)                 # VI0 ch2: progressive 320x240
    v.w(0x601C, 240 << 16 | 320)
    v.qt.write(EVT, b'\xee' * YN * 64)
    v.w(b + L(0x138), 0)
    v.w(b + L(0x13C), SZ | SZ << 8 | (XN - 1) << 16 | (YN - 1) << 24)
    v.w(b + L(0x1F0), GAU)
    v.w(b + L(0x1F8), EVT)
    v.w(b + L(0x1FC), EVT)
    v.slot(0x50, 0, ctrl_reg(0, ch, 0x3, b))
    v.ww16(b + L(0x238), 0x50 * 8)
    v.w(0x6408, 1 << ch)
    v.w(0x6404, 1 << 24)
    v.w(0x6630, 0xFFFFFFFF)
    v.w(0x662C, 0xFFFFFFFF)
    v.w(0x6438, 1 << ch)
    v.w(0x643C, 1 << ch)                    # learning restarts
    v.step_until(lambda: bool(v.r(0x6630) & 1 << ch))
    n = v.qt.readl(GAU + XN * YN * 32)
    check('restart: the EVT map is the square alone',
          evt_map(v, EVT, XN, YN), sq_mbs(n, XN, YN, SZ))
    check('0x643C consumed, 0x6634 set', (v.r(0x643C) & 1 << ch, bool(v.r(0x6634) & 1 << ch)),
          (0, True))
    check('tamper flag', bool(v.r(0x662C) & 1 << ch), tamper)
    v.w(0x6630, 1 << ch)
    v.step_until(lambda: bool(v.r(0x6630) & 1 << ch))
    n2 = v.qt.readl(GAU + XN * YN * 32)
    check('the next MD frame: GAU trailer counts', n2, n + 1)
    check('events: the square now and before',
          evt_map(v, EVT, XN, YN), sq_mbs(n2, XN, YN, SZ) | sq_mbs(n, XN, YN, SZ))
    # a captured frame shows the square and reports MD in STATUS1
    frame_list(v, ch, 0, 0x18, 0xB0, 0x50, 0x51, FRM, 0, 0, 0x0002, 320, 64)
    v.w(0x663C, 0xFFFFFFFF)
    v.step_until(lambda: bool(v.r(0x663C) & 1 << ch))
    s0, s1 = v.rslot(0x18), v.rslot(0x19)
    m = (s0[0] >> 16) & 0xFF
    want1 = 1 << 13 | 1 << 16 | 1 << 21 | (1 << 18 if tamper else 0)
    check('STATUS1: MD DMA done, MD done, MD ran%s' % (', tamper' if tamper else ''),
          s1[1] & (1 << 13 | 1 << 16 | 1 << 18 | 1 << 21), want1)
    x0 = 16 + (m % 8) * 32
    line = v.qt.read(FRM + 20 * 640, 640)
    check('the square: inverted luma in it, the ramp outside',
          (line[(x0 + 2) * 2 + 1], line[(x0 - 2) * 2 + 1]),
          ((255 - (x0 + 2 + 20)) & 0xFF, (x0 - 2 + 20) & 0xFF))
    v.w(0x6438, 0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default='./qemu-src/build/qemu-system-aarch64')
    ap.add_argument('--qemu-arm', default='./qemu-src/build/qemu-system-arm')
    args = ap.parse_args()
    for machine in ('nt98331', 'nt98332'):
        qt = QTest(args.qemu, machine)
        try:
            v = Vcap(qt)
            print('%s:' % machine)
            test_tick_and_timers(v)
            if machine == 'nt98331':
                test_lli(v)
                test_md(v, False)
        finally:
            qt.close()
    qt = QTest(args.qemu, 'nt98331', ['-global', 'nvt-vcap316.tamper=on'])
    try:
        test_md(Vcap(qt), True)
    finally:
        qt.close()
    na51068(True)
    for machine in ('nt98323', 'nt98321'):
        qt = QTest(args.qemu_arm, machine)
        try:
            v = Vcap(qt)
            print('%s:' % machine)
            test_tick_and_timers(v)
            test_lli(v)
            test_md(v, False)
        finally:
            qt.close()
    na51068(False)
    print('%d failure(s)' % failures)
    sys.exit(1 if failures else 0)


if __name__ == '__main__':
    main()
