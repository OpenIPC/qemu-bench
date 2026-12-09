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
    frame's pattern in DDR (YUV422 with a line skip; YUV420 with the CrCb
    (NV21) plane at UVOFS, on an odd path; YUV420 SCE in the nvt-sce.h
    stand-in, within HDAL's 3/4 buffer); the status words written back and
    0x663C; the next NULL parks the path;
  - a path stopped through 0x6410 drops the frame it has in flight;
  - border extension: EXT_V / EXT_H and the palette colour around it;
  - motion detection: the moving square in the frame, the EVT map of the
    MBs it covers now and covered before, the GAU trailer, STATUS1's MD
    bits, 0x6630 / 0x6634, a 0x643C restart; tamper=on.
  - the AHD receiver on I2C 1 (ahd=): the IDs libfvideo probes (NVP6158C
    at 0x30 and the absent Techpoint at 0x44; ahd=tp2830), the no-video
    mask and format codes of ahd-cameras, banked read-back, and the
    capture of a channel following the receiver's port time slots: the
    camera's pattern, black for a slot with no camera; the same through
    a TP2830's port mux (0xF6 + port, 0x50 + port) on both chips.

The same on NA51068 (nt98323 / nt98321, na51068=on: 0xF9D00000, SPI 5,
channels 0x280 apart, the blocks from the source crop on 0x40 higher,
LL_CUR / LL_NEXT at +0x260 / +0x268, 16 mask windows in the capability).

    python3 qemu/tests/test-nvt-vcap316.py [--qemu PATH] [--qemu-arm PATH]
"""
import argparse, json, os, shutil, socket, struct, sys, tempfile, time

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


def qmp(sock_path, cmd, **args):
    """One QMP command on the monitor socket; returns its 'return'."""
    sk = socket.socket(socket.AF_UNIX)
    sk.connect(sock_path)
    f = sk.makefile('rw', buffering=1)
    f.readline()                                    # greeting
    for c, a in (('qmp_capabilities', {}), (cmd, args)):
        f.write(json.dumps({'execute': c, 'arguments': a}) + '\n')
        f.flush()
        while True:
            r = json.loads(f.readline())
            if 'return' in r or 'error' in r:
                break
    sk.close()
    return r.get('return', r.get('error'))


def pair(cb, cr):
    """
    A 4:2:0 chroma pair as both chips' capture writes it: Cr first (NV21).
    HDAL's YUV420 is NV21 on NA51068 and NA51103 (NT9832x SDK
    vendor_common.h, VENDOR_COMMON_PXLFMT_YUV420_TYPE); the machines set
    the model's yuv420-nv21.
    """
    return bytes([cr, cb])


def check(name, got, want):
    global failures
    ok = got == want
    print('  %s %s' % ('ok  ' if ok else 'FAIL', name))
    if not ok:
        print('       got  %r\n       want %r' % (got, want))
        failures += 1


def VI_CFG(ch):
    return 0x6000 + ch // 4 * 0x28 + 0x08 + ch % 4 * 8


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
    check('capability: 4 VIs, mask windows, every path scales (bits 7:4)',
          v.r(0x67DC), 0x004010F4 if NA68 else 0x004008F4)


def frame_list(v, ch, p, normal, upd, park, tail, addr, skip, uvofs, subch,
               w, h, addr1=None, tc=(0, 0), rng=0, dma_w=None):
    """The driver's shape: normal table -> update table -> NEXT_LLI.
    dma_w: DMA_W when it is not the target crop's width (SCE)."""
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
    v.slot(upd + 0, half(w if dma_w is None else dma_w),
           ctrl_reg(2, ch, be, b + L(0x18) + p // 2 * 4))
    v.slot(upd + 1, tc[0] | (tc[0] + w - 1) << 16,
           ctrl_reg(2, ch, 0xF, b + L(0x190) + p * 8))
    v.slot(upd + 2, tc[1] | (tc[1] + h - 1) << 16 | rng << 30,
           ctrl_reg(2, ch, 0xF, b + L(0x194) + p * 8))
    v.slot(upd + 3, 0, ctrl_ptr(4, ch, p, LLI + tail * 8))
    # fire
    v.slot(park, 0, ctrl_ptr(5, ch, p, LLI + normal * 8))


def test_lli_sce(v, ch, b):
    SCE = BUF + 0x5000
    v.qt.write(SCE, b'\xee' * 0x200)
    frame_list(v, ch, 1, 0x10, 0xA0, 0x43, 0x44, SCE, 0, 48 * 4,
               0x0902, 64, 4, dma_w=48)
    v.w(0x663C, 0xFFFFFFFF)
    v.step_until(lambda: v.rw16(b + L(0x23A)) == 0x44 * 8)
    v.step_until(lambda: v.r(0x663C) & 1 << ch)
    cr = (v.rslot(0x10)[0] >> 16) & 0xFF
    want_y = bytes((-(-i * 64 // 48) + l) & 0xFF for l in range(4) for i in range(48))
    check('SCE: each luma line in 48 bytes', v.qt.read(SCE, 48 * 4), want_y)
    check('SCE: the CrCb lines (pairs kept) 48 * 4 on',
          v.qt.read(SCE + 48 * 4, 96), pair(0x40 + ch * 8 + 2, cr) * 48)
    check('SCE: nothing past 3/4 of the plain picture',
          v.qt.read(SCE + 288, 4), b'\xee' * 4)


def test_lli(v):
    print('nvt-vcap316: link list, YUV422 / YUV420 frames, status write-back')
    ch = 1                                  # VI0 ch1: B = the stride
    b = ch * STRIDE
    W, H, SKIP = 64, 8, 16
    # VI0 ch1: progressive, 320x240
    v.w(0x6010, 1 << 4)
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
    check('YUV420 CrCb plane at UVOFS, h / 2 lines',
          v.qt.read(Y420 + 0x100, 64), pair(0x40 + ch * 8 + 2, cr) * 32)
    check('STATUS0 of path 1', s0[1] >> 22, 1 << 7 | ch << 2 | 1)

    # path 1 again, YUV420 SCE (SUBCH bit 8) 64x4, as open_vcap316 and
    # both chips' vendor tasklets program HDAL's 3/4 layout: DMA_W
    # (64 / 32) * 24 = 48, lines 48 bytes apart, the CbCr 48 * 4 on;
    # nvt-sce.h's stand-in: each line resampled into 48 bytes, nothing past
    # the 288-byte picture (NA51103's live view and main streams are such
    # outputs: written plain they ran into the next buffer of the pool)
    test_lli_sce(v, ch, b)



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
    v.w(0x6010, 0)                          # VI0 ch1 interlaced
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
    v.w(0x6010, 1 << 4)
    cr = (v.rslot(0x30)[0] >> 16) & 0xFF
    cb = 0x40 + ch * 8 + 6
    for f, a in ((0, F0), (1, F1)):
        check('interlaced field %d: luma rows 0, 1 (frame lines %d, %d)'
              % (f, f, 2 + f),
              v.qt.read(a, 16), b'\x1f' * 8 + bytes(x + f for x in range(8)))
        check('interlaced field %d: CrCb row 0 the border, row 1 the picture'
              % f, v.qt.read(a + 0x80, 16),
              pair(0x20, 0x30) * 4 + pair(cb, cr) * 4)

    # 0x6414 stops channels 8..15: ch 12's frame dropped, ch 4's not
    A = {4: BUF + 0x8000, 12: BUF + 0x9000}
    for n, c in enumerate((4, 12)):
        cfg = 0x6000 + c // 4 * 0x28 + 8 + c % 4 * 8
        v.w(cfg, 1 << 4)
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

    # the vendor tasklet's update lists also write 1 << ch to 0x6668 /
    # 0x666C; with the 24 masks 0x6500..0x655C all set (as the vendor
    # driver leaves them) that holds no interrupt: only 0x6600..0x665C have
    # masks (the stock AHB80N04R-MH-V3 App sat in the IRQ handler for good)
    for m in range(0x6500, 0x6560, 4):
        v.w(m, 0xFFFFFFFF)
    frame_list(v, 4, 0, 0x130, 0x140, 0x121, 0x122, A[4], 0, 0, 0x0002,
               16, 2)
    v.slot(0x143, 1 << 4, ctrl_reg(2, 4, 0xF, 0x6668))
    v.slot(0x144, 0, ctrl_ptr(4, 4, 0, LLI + 0x122 * 8))
    v.step_until(lambda: v.rw16(4 * STRIDE + L(0x238)) == 0x122 * 8)
    check('an update list sets 0x6668: polled, SPI %d stays low' % SPI,
          (v.r(0x6668), v.pending()), (1 << 4, False))
    v.w(0x6668, 0xFFFFFFFF)
    v.step(2 * FRAME_NS)
    v.w(0x6408, 1 << ch)


def sq_mbs(n, xn, yn, sz):
    x0 = 16 + (n % 8) * 32
    return {(x, y) for y in range(yn) for x in range(xn)
            if x * sz < x0 + 32 and x * sz + sz > x0 and y * sz < 48 and y * sz + sz > 16}


def evt_map(v, addr, xn, yn):
    """{(x, y): event bits} of the MBs with any: EVT is active low (a 0 bit
    the event, as the vendor's vendor_md_get_result() reads it)."""
    got = {}
    for y in range(yn):
        row = v.qt.read(addr + y * 64, 64)
        for x in range(xn):
            e = ~(row[x // 4] >> (x % 4 * 2)) & 3
            if e:
                got[(x, y)] = e
    return got


def mbs(*sets):
    """{(x, y): bits} from (set, bits) pairs, later ones on top."""
    out = {}
    for mset, bits in sets:
        for mb in mset:
            out[mb] = bits
    return out


MD_DEFAULTS = [(0x140, 0x73320020), (0x144, 0x40000A00), (0x148, 0x4646401E),
               (0x14C, 0)] + [(0x150 + l * 0x10 + k * 4, w) for l in range(4)
                              for k, w in enumerate((0x7FE00020, 0x00334E72,
                                                     0x00007F00, 0x00800C80))]


MD_EVT, MD_GAU, MD_FRM, MD_LVL = (BUF + 0x10000, BUF + 0x20000,
                                  BUF + 0x30000, BUF + 0x40000)


def md_setup(v, ch, XN=20, YN=15, SZ=16):
    """MD on channel ch of a progressive 320x240 VI 0, as vcap_md.c sets it
    up (its defaults, the difference events every frame), learning
    restarted; returns md_frame(), which waits for the next MD frame and
    gives its number."""
    b = ch * STRIDE
    EVT, GAU, LVL = MD_EVT, MD_GAU, MD_LVL
    v.w(VI_CFG(ch), 1 << 4)                 # BT.656, progressive 320x240
    v.w(VI_CFG(ch) + 4, 240 << 16 | 320)
    v.qt.write(EVT, b'\xee' * YN * 64)
    v.qt.write(LVL, bytes(YN * 64))
    v.w(b + L(0x138), 0)
    v.w(b + L(0x13C), SZ | SZ << 8 | (XN - 1) << 16 | (YN - 1) << 24)
    for off, val in MD_DEFAULTS:            # vcap_md_defaults()
        v.w(b + L(off), val)
    v.w(b + L(0x144), 0x40000100)           # difference events every frame
    v.w(b + L(0x1F0), GAU)
    v.w(b + L(0x1F4), LVL)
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

    def md_frame():
        v.w(0x6630, 1 << ch)
        v.step_until(lambda: bool(v.r(0x6630) & 1 << ch))
        return v.qt.readl(GAU + XN * YN * 32)
    return md_frame


def test_md(v):
    print('nvt-vcap316: motion detection')
    ch = 2
    b = ch * STRIDE
    EVT, GAU, FRM, LVL = MD_EVT, MD_GAU, MD_FRM, MD_LVL
    XN, YN, SZ = 20, 15, 16
    md_frame = md_setup(v, ch)

    def sq(n):
        return sq_mbs(n, XN, YN, SZ)

    v.step_until(lambda: bool(v.r(0x6630) & 1 << ch))
    n0 = v.qt.readl(GAU + XN * YN * 32)
    check('restart: no previous frame, every model new: no events',
          evt_map(v, EVT, XN, YN), {})
    check('EVT is active low: a row without events reads all ones',
          v.qt.read(EVT + 5 * 64, 64), b'\xff' * 64)
    check('0x643C consumed, 0x6634 set', (v.r(0x643C) & 1 << ch, bool(v.r(0x6634) & 1 << ch)),
          (0, True))
    check('no tamper: the ramp has edges (each MB 16 + 16 from its '
          'neighbours, the edge threshold 30)', bool(v.r(0x662C) & 1 << ch),
          False)
    rec = struct.unpack('<HHHH', v.qt.read(GAU, 8)) + \
        struct.unpack('<H', v.qt.read(GAU + 20, 2))
    check('GAU record of MB (0, 0): one component, all the weight (Q15), '
          'mean 15 (x 16), variance sigma^2 (x 16), texture 1.875 (x 16)',
          rec, (1, 32768, 240, 625 * 16, 30))
    n1 = md_frame()
    check('the next MD frame: GAU trailer counts', n1, n0 + 1)
    check('frame difference and the model: the square now and where the '
          'first model has it (both bits)',
          evt_map(v, EVT, XN, YN), mbs((sq(n0), 3), (sq(n1), 3)))
    n2 = md_frame()
    check('then: the square 3, where it was 2 (difference only), the first '
          'model\'s ghost 1 (learning only)',
          evt_map(v, EVT, XN, YN), mbs((sq(n0), 1), (sq(n1), 2), (sq(n2), 3)))
    # the next square's MBs at level 2, whose thresholds nothing exceeds
    lvl = bytearray(YN * 64)
    for (x, y) in sq(n2 + 1):
        lvl[y * 64 + x // 4] |= 2 << (x % 4 * 2)
    v.qt.write(LVL, bytes(lvl))
    v.w(b + L(0x158) + 2 * 0x10, 0xFF | 0x7F << 8 | 0x7FF << 16)
    v.w(b + L(0x15C) + 2 * 0x10, 0x00800000 | 0xFFF << 6)
    n3 = md_frame()
    check('LVL level 2 (luma 255, texture difference 0x7FF, GM_MD2 0xFFF): '
          'the square there has no event', evt_map(v, EVT, XN, YN),
          mbs((sq(n0), 1), (sq(n2), 2)))
    # level 0 learns at once (alpha 32767): ghosts last a frame
    v.qt.write(LVL, bytes(YN * 64))
    v.w(b + L(0x150), 32767 | 1 << 16)
    md_frame()
    n5 = md_frame()
    check('alpha 32767: the square and the frame-old ghost only',
          evt_map(v, EVT, XN, YN), mbs((sq(n5 - 1), 3), (sq(n5), 3)))
    # scene change at any foreground (0x144 [31:24] 0): every model new
    v.w(b + L(0x144), 0x00000100)
    v.w(0x6628, 1 << ch)
    md_frame()
    check('a scene change, which 0x6628 reports', bool(v.r(0x6628) & 1 << ch),
          True)
    n7 = md_frame()
    check('then new models: the difference events alone',
          evt_map(v, EVT, XN, YN), mbs((sq(n7 - 1), 2), (sq(n7), 2)))
    v.w(b + L(0x144), 0x40000100)
    v.w(b + L(0x150), 0x7FE00020)
    v.w(0x643C, 1 << ch)
    md_frame()
    check('0x643C again: no events', evt_map(v, EVT, XN, YN), {})
    # output mode 3, "skip next": every second frame
    v.w(b + L(0x14C), 3)
    a = md_frame()
    b2 = md_frame()
    check('output mode 3: MD on every second frame (the trailer moves by 2)',
          b2 - a, 2)
    v.w(b + L(0x14C), 0)
    # a captured frame shows the square and reports MD in STATUS1
    frame_list(v, ch, 0, 0x18, 0xB0, 0x50, 0x51, FRM, 0, 0, 0x0002, 320, 64)
    v.w(0x663C, 0xFFFFFFFF)
    v.step_until(lambda: bool(v.r(0x663C) & 1 << ch))
    s0, s1 = v.rslot(0x18), v.rslot(0x19)
    m = (s0[0] >> 16) & 0xFF
    check('STATUS1: MD DMA done, MD done, MD ran (no scene change, no '
          'tamper)', s1[1] & (1 << 13 | 1 << 16 | 1 << 17 | 1 << 18 | 1 << 21),
          1 << 13 | 1 << 16 | 1 << 21)
    x0 = 16 + (m % 8) * 32
    line = v.qt.read(FRM + 20 * 640, 640)
    check('the square: Y 0xEB in it, the ramp outside',
          (line[(x0 + 2) * 2 + 1], line[(x0 - 2) * 2 + 1]),
          (0xEB, (x0 - 2 + 20) & 0xFF))
    v.w(0x6438, 0)


def diff_mbs(m):
    """The MBs of an EVT map with the difference event (bit 1)."""
    return {mb for mb, e in m.items() if e & 2}


def test_md_params(v):
    """GM_MD2, the time period, TB, TBG and sigma (0x140, 0x144, the
    levels' +4 / +0xC), as nvt-vcap316 uses them."""
    print('nvt-vcap316: MD parameters')
    ch = 2
    b = ch * STRIDE
    XN, YN, SZ = 20, 15, 16
    md_frame = md_setup(v, ch)

    def sq(n):
        return set(sq_mbs(n, XN, YN, SZ))

    def evt():
        return evt_map(v, MD_EVT, XN, YN)

    md_frame()
    md_frame()
    v.w(b + L(0x15C), 0x00800000 | 0xFFF << 6)
    md_frame()
    check('GM_MD2 0xFFF: no difference event', diff_mbs(evt()), set())
    v.w(b + L(0x15C), 0x00800000 | 50 << 6)
    n = md_frame()
    check('GM_MD2 50 (mean |difference| x 16): the square now and where it '
          'was', diff_mbs(evt()), sq(n) | sq(n - 1))
    # every third MD frame, against the one three before; held between
    v.w(b + L(0x144), 0x40000300)
    v.w(0x643C, 1 << ch)
    ns, maps = [], []
    for i in range(7):
        ns.append(md_frame())
        maps.append(diff_mbs(evt()))
    check('time period 3: restarted, no reference yet', maps[0], set())
    check('frames 1, 2 hold it', (maps[1], maps[2]), (set(), set()))
    check('frame 3: the square now and three frames before',
          maps[3], sq(ns[3]) | sq(ns[0]))
    check('frames 4, 5 hold frame 3\'s', (maps[4], maps[5]),
          (maps[3], maps[3]))
    check('frame 6: against frame 3', maps[6], sq(ns[6]) | sq(ns[3]))
    v.w(b + L(0x144), 0x40000100)
    # TB 0 at level 2 on two still MBs: never within it of a component
    lvl = bytearray(YN * 64)
    for x in (0, 1):
        lvl[5 * 64 + x // 4] |= 2 << (x % 4 * 2)
    v.qt.write(MD_LVL, bytes(lvl))
    v.w(b + L(0x154) + 0x20, 0x00334E72 & ~(0x1F << 1))
    md_frame()
    check('TB 0 (level 2 on MBs (0, 5), (1, 5)): learning events though '
          'nothing moves there',
          {mb: e for mb, e in evt().items() if mb[1] == 5},
          {(0, 5): 1, (1, 5): 1})
    v.qt.write(MD_LVL, bytes(YN * 64))
    v.w(b + L(0x154) + 0x20, 0x00334E72)
    md_frame()
    # TBG 0: no component is background; every MB foreground
    v.w(b + L(0x140), 0x00000020)
    v.w(0x6628, 1 << ch)
    md_frame()
    m = evt()
    check('TBG 0: every MB a learning event, a scene change (0x6628)',
          (len([e for e in m.values() if e & 1]), bool(v.r(0x6628) & 1 << ch)),
          (XN * YN, True))
    v.w(b + L(0x140), 0x73320020)
    # sigma: the variance a new component starts with
    v.w(b + L(0x154), (0x00334E72 & ~(0x1F << 6)) | 10 << 6)
    v.w(0x643C, 1 << ch)
    md_frame()
    check('sigma 10: a new model\'s variance 100 (x 16)',
          struct.unpack('<H', v.qt.read(MD_GAU + 6, 2))[0], 100 * 16)
    v.w(0x6438, 0)


def test_picture(qemu):
    """picture= / picture-alt= / picture-period=: a P6 with a header comment
    and maxval 127 (scaled to 255) and a black one; each interlaced frame
    shows one scene in both fields, across a period boundary; capture on
    with picture-alt sends the MD reference's scene (the "pic"
    subsection)."""
    print('nvt-vcap316: picture= scenes')
    d = tempfile.mkdtemp()
    white, black = os.path.join(d, 'w.ppm'), os.path.join(d, 'k.ppm')
    open(white, 'wb').write(b'P6\n# a comment\n8 4\n# another\n127\n' +
                            b'\x7f' * 8 * 4 * 3)
    open(black, 'wb').write(b'P6 8 4 255\n' + b'\0' * 8 * 4 * 3)
    mon, mig = os.path.join(d, 'qmp.sock'), os.path.join(d, 'vcap.mig')
    qt = QTest(qemu, 'nt98331', [
        '-global', 'nvt-vcap316.picture=' + white,
        '-global', 'nvt-vcap316.picture-alt=' + black,
        '-global', 'nvt-vcap316.picture-period=1',
        '-qmp', 'unix:%s,server=on,wait=off' % mon])
    try:
        v = Vcap(qt)
        ch, W, H = 1, 32, 4
        b = ch * STRIDE
        v.w(0x6010, 0)                      # VI0 ch1 interlaced, 64x8
        v.w(0x6014, 4 << 16 | 64)
        v.slot(0x40, 0, ctrl_reg(0, ch, 0x3, b))
        v.ww16(b + L(0x238), 0x40 * 8)
        v.ww16(b + L(0x230), 0x40 * 8)
        v.w(0x6408, 1 << ch)
        v.w(0x6404, 1 << 24)
        F0, F1 = BUF, BUF + 0x1000
        park, frames = 0x40, []
        while len(frames) < 60:
            v.qt.write(F0, b'\xee' * 0x200)
            v.qt.write(F1, b'\xee' * 0x200)
            frame_list(v, ch, 0, 0x00, 0x80, park, park + 1, F0, 0, 0,
                       0x0002, W, H, addr1=F1)
            v.w(0x663C, 0xFFFFFFFF)
            v.step_until(lambda: v.rw16(b + L(0x238)) == (park + 1) * 8)
            v.step_until(lambda: bool(v.r(0x663C) & 1 << ch))
            frames.append(tuple(set(v.qt.read(a, W * 2 * H)[1::2])
                                for a in (F0, F1)))
            park = 0x40 + (park + 1 - 0x40) % 0x30
        check('the first frame: the maxval-127 picture with comments, luma '
              '255 in both fields', frames[0], ({255}, {255}))
        check('both scenes seen over 60 frames (a period boundary)',
              {f[0] == {255} for f in frames} | {f[0] == {0} for f in frames},
              {True, False})
        check('every frame: one scene in both fields, uniform',
              [f for f in frames if f[0] != f[1] or len(f[0]) != 1], [])
        qmp(mon, 'migrate', uri='file:' + mig)
        for _ in range(200):
            r = qmp(mon, 'query-migrate')
            if r.get('status') in ('completed', 'failed'):
                break
            time.sleep(0.05)
        check('capture on, picture-alt: the "pic" subsection sent',
              b'nvt-vcap316/pic' in open(mig, 'rb').read(), True)
    finally:
        qt.close()
        shutil.rmtree(d, ignore_errors=True)


def test_tamper(qemu):
    """Tamper detection from the picture: a covered (black) or fogged (flat
    grey) camera, nvt-vcap316's "cover" / "fog" (a bit a camera, set at
    run time), against the thresholds of 0x144 [16] / 0x148."""
    print('nvt-vcap316: tamper detection (camera covered, fogged)')
    d = tempfile.mkdtemp()
    mon = os.path.join(d, 'qmp.sock')
    qt = QTest(qemu, 'nt98331', ['-qmp', 'unix:%s,server=on,wait=off' % mon])
    try:
        v = Vcap(qt)
        ch = 2
        b = ch * STRIDE
        md_frame = md_setup(v, ch)

        def flags():
            v.w(0x662C, 1 << ch)
            v.w(0x6628, 1 << ch)
            md_frame()
            return (bool(v.r(0x662C) & 1 << ch), bool(v.r(0x6628) & 1 << ch))

        def cam(prop, val):
            qmp(mon, 'qom-set', path='/machine/vcap', property=prop,
                value=val)

        md_frame()
        check('the ramp: no tamper, no scene change', flags(), (False, False))
        cam('cover', 0xFFFFFFFF)
        check('covered (black): tamper, edge-based (no MB has edges), and a '
              'scene change', flags(), (True, True))
        check('still covered: tamper, the models now the black picture: no '
              'scene change', flags(), (True, False))
        v.w(b + L(0x144), 0x40010100)
        check('intensity-based: tamper (every MB under Y 70)', flags()[0],
              True)
        v.w(b + L(0x148), 0x8146401E)
        check('its window threshold 129: off', flags()[0], False)
        v.w(b + L(0x148), 0x4646401E)
        # a captured frame: black, and tamper in STATUS1
        frame_list(v, ch, 0, 0x18, 0xB0, 0x50, 0x51, MD_FRM, 0, 0, 0x0002,
                   320, 64)
        v.w(0x663C, 0xFFFFFFFF)
        v.step_until(lambda: bool(v.r(0x663C) & 1 << ch))
        s1 = v.rslot(0x19)
        check('a frame of the covered camera: black, STATUS1 bit 18 '
              '(tamper)', (v.qt.read(MD_FRM + 20 * 640, 4),
                           bool(s1[1] & 1 << 18)),
              (bytes([0x80, 0x10, 0x80, 0x10]), True))
        cam('cover', 0)
        cam('fog', 0xFFFFFFFF)
        flags()
        check('fogged (flat grey), intensity-based: no tamper (Y 0x80)',
              flags()[0], False)
        v.w(b + L(0x144), 0x40000100)
        check('edge-based: tamper (no edges)', flags()[0], True)
        cam('fog', 0)
        check('the lens clear again: no tamper', flags()[0], False)
        v.w(0x6438, 0)
    finally:
        qt.close()
        shutil.rmtree(d, ignore_errors=True)


# ---- the pipeline: source crop, masks, scaler, target crop, range ----------

def clip8(x):
    return 0 if x < 0 else 255 if x > 255 else x


def sd_lpf(c, line, i):
    s = 2 * (c[0] + c[1] + c[2]) + c[3]
    if s <= 0:
        return line[i]
    n = len(line)
    acc = sum(c[3 - abs(j)] * line[min(max(i + j, 0), n - 1)] for j in range(-3, 4))
    return (acc + s // 2) // s


def sd_plane(src, cw, chh, pw, ph, tx, ty, ow, oh, hstep, vstep, hc, vc):
    """The model's scaler: 7-tap low-pass, then linear interpolation."""
    hb = []
    for y in range(chh):
        line = src[y * cw:(y + 1) * cw]
        lp = [sd_lpf(hc, line, x) for x in range(cw)]
        row = []
        for x in range(pw):
            pos = min(tx + x, ow - 1) * hstep
            i, fr = min(pos >> 12, cw - 1), pos & 0xFFF
            i1 = min(i + 1, cw - 1)
            row.append(clip8((lp[i] * (4096 - fr) + lp[i1] * fr + 2048) >> 12))
        hb.append(row)
    out = []
    for y in range(ph):
        pos = min(ty + y, oh - 1) * vstep
        i, fr = min(pos >> 12, chh - 1), pos & 0xFFF
        i1 = min(i + 1, chh - 1)
        for x in range(pw):
            col = [hb[r][x] for r in range(chh)]
            a, bb = sd_lpf(vc, col, i), sd_lpf(vc, col, i1)
            out.append(clip8((a * (4096 - fr) + bb * fr + 2048) >> 12))
    return out


PALETTE = [0x8080EB, 0x808010, 0xF05A52, 0x6EF029, 0x9210D2, 0x515B51,
           0xA15B51, 0x3FCB69]
EIGHTHS = [0, 2, 3, 4, 5, 6, 7, 8]


def render(cam, scx, scy, cw, chh, cb, cr, wins, yfn):
    """The crop's Y / Cb / Cr with the masks (x0, x1, y0, y1, colour, alpha)."""
    pl = [[yfn(scx + x, scy + y) for y in range(chh) for x in range(cw)],
          [cb] * (cw * chh), [cr] * (cw * chh)]
    for (x0, x1, y0, y1, col, a) in wins:
        pal = PALETTE[col]
        k = EIGHTHS[a]
        for y in range(max(y0, scy), min(y1 + 1, scy + chh)):
            for x in range(max(x0, scx), min(x1 + 1, scx + cw)):
                o = (y - scy) * cw + x - scx
                for c in range(3):
                    pl[c][o] = (pl[c][o] * (8 - k) + (pal >> (8 * c) & 0xFF) * k + 4) // 8
    return pl


def uyvy(pl, w, h):
    out = bytearray()
    for y in range(h):
        for x in range(0, w, 2):
            o = y * w + x
            out += bytes([pl[1][o], pl[0][o], pl[2][o], pl[0][o + 1]])
    return bytes(out)


def coef_words(c):
    return (c[0] & 0x3FF | (c[1] & 0x3FF) << 16, c[2] & 0x3FF | (c[3] & 0x3FF) << 16)


def test_pipeline(v):
    print('nvt-vcap316: source crop, privacy masks, scaler, target crop')
    ch = 3
    b = ch * STRIDE
    cfg = VI_CFG(ch)
    v.w(cfg, 1 << 4)                    # VI0 ch3: progressive 320x240
    v.w(cfg + 4, 240 << 16 | 320)
    for p in range(4):
        v.slot(0x70 + p, 0, ctrl_reg(0, ch, 0xC if p & 1 else 0x3, b + p // 2 * 4))
        v.ww16(b + L(0x238) + p * 2, (0x70 + p) * 8)
        v.ww16(b + L(0x230) + p * 2, (0x70 + p) * 8)
    for i, c in enumerate(PALETTE):
        v.w(0x6300 + i * 4, c)
    # masks: in the source, field lines; MASK_Y [31:28] the paths
    wins = {0: (8, 23, 4, 11, 1, 7, 0b0010), 1: (16, 31, 8, 15, 2, 3, 0b0010),
            2: (100, 131, 40, 55, 4, 7, 0b0001)}
    if NA68:
        wins[9] = (40, 47, 20, 23, 5, 5, 0b0010)  # NA51068's windows 8..15
    for w in range(16 if NA68 else 8):
        v.w(b + 0x28 + w * 8, 0)
        v.w(b + 0x2C + w * 8, 0)
    for w, (x0, x1, y0, y1, col, a, paths) in wins.items():
        v.w(b + 0x28 + w * 8, x0 | col << 12 | x1 << 16)
        v.w(b + 0x2C + w * 8, y0 | a << 12 | y1 << 16 | paths << 28)
    # path 0: crop (16, 8) 256x128 scaled to 128x64, vcap_path_compute()'s
    # step and the scaler rules' coefficients
    SCX, SCY, SCW, SCH, OW, OH = 16, 8, 256, 128, 128, 64
    hs, vs = (SCW - 1) * 4096 // (OW - 1), (SCH - 1) * 4096 // (OH - 1)
    HC, VC = (0, 1, 13, 36), (0, 0, 20, 24)
    v.w(b + L(0x68), SCX | SCW << 16)
    v.w(b + L(0x6C), SCY | SCH << 16)
    v.w(b + 0x08, OW | OH << 16)
    v.w(b + L(0x88), (0x800 - hs // 2) << 14 & 0xFFFFFFFF | 0x100)
    v.w(b + L(0x8C), hs | vs << 16)
    hw, vw = coef_words(HC), coef_words(VC)
    v.w(b + L(0x98), hw[0])
    v.w(b + L(0x9C), hw[1])
    v.w(b + L(0xA0), vw[0])
    v.w(b + L(0xA4), vw[1])
    # path 1: no scaling (SUBCH bit 0), crop (8, 4) 64x32, target crop
    # (4, 2) 48x28 of it
    v.w(b + L(0x68) + 8, 8 | 64 << 16)
    v.w(b + L(0x6C) + 8, 4 | 32 << 16)
    v.w(b + 0x0C, 64 | 32 << 16)
    A0, A1 = BUF + 0x50000, BUF + 0x60000
    v.qt.write(A0, b'\xee' * 0x8000)
    v.qt.write(A1, b'\xee' * 0x2000)
    frame_list(v, ch, 0, 0x140, 0x160, 0x70, 0x74, A0, 0, 0, 0x0002, OW, OH)
    frame_list(v, ch, 1, 0x150, 0x168, 0x71, 0x75, A1, 0, 0, 0x0003, 48, 28,
               tc=(4, 2))
    v.w(0x6408, 1 << ch)
    v.w(0x6404, 1 << 24)
    v.w(0x663C, 0xFFFFFFFF)
    v.step_until(lambda: v.rw16(b + L(0x23A)) == 0x75 * 8)
    v.step_until(lambda: bool(v.r(0x663C) & 1 << ch))
    cr0 = (v.rslot(0x140)[0] >> 16) & 0xFF
    cr1 = (v.rslot(0x150)[0] >> 16) & 0xFF

    def ramp(x, y):
        return (x + y) & 0xFF

    def wl(p):
        return [w[:6] for w in wins.values() if w[6] >> p & 1]
    pl = render(ch, SCX, SCY, SCW, SCH, 0x40 + ch * 8, cr0, wl(0), ramp)
    sc = [sd_plane(pl[k], SCW, SCH, OW, OH, 0, 0, OW, OH, hs, vs, HC, VC)
          for k in range(3)]
    got = v.qt.read(A0, OW * OH * 2)
    check('path 0: 256x128 at (16, 8) scaled to 128x64 (low-pass, linear '
          'interpolation), its mask with it', got == uyvy(sc, OW, OH), True)
    def cdist(a, e):
        return min((a - e) % 256, (e - a) % 256)
    near = sum(1 for y in range(OH) for x in range(OW)
               if cdist(got[(y * OW + x) * 2 + 1],
                        (SCX + SCY + (x * hs + y * vs) // 4096) & 0xFF) <= 2)
    check('path 0: the ramp, (x + y) * 2 from (16, 8), where no mask and no '
          'wrap', near > OW * OH * 85 // 100, True)
    pl = render(ch, 8, 4, 64, 32, 0x40 + ch * 8 + 2, cr1, wl(1), ramp)
    want = uyvy([[pl[k][(y + 2) * 64 + x + 4] for y in range(28) for x in range(48)]
                 for k in range(3)], 48, 28)
    check('path 1: crop (8, 4), target crop (4, 2) 48x28, masks 0 and 1 '
          '(100 %%, 50 %% on top)%s; path 0\'s mask not in it' %
          (', 9 (62.5 %)' if NA68 else ''), v.qt.read(A1, 48 * 28 * 2), want)
    # the VI's 2:1 skip and a range conversion to 16..235: path 1 again
    for w in wins:
        v.w(b + 0x2C + w * 8, 0)
    v.w(cfg, 1 << 4 | 2 << 16)
    v.qt.write(A1, b'\xee' * 0x2000)
    frame_list(v, ch, 1, 0x150, 0x168, 0x75, 0x77, A1, 0, 0, 0x0003, 48, 28,
               tc=(4, 2), rng=2)
    v.w(0x663C, 0xFFFFFFFF)
    v.step_until(lambda: v.rw16(b + L(0x23A)) == 0x77 * 8)
    v.step_until(lambda: bool(v.r(0x663C) & 1 << ch))
    cr1 = (v.rslot(0x150)[0] >> 16) & 0xFF
    pl = render(ch, 8, 4, 64, 32, 0x40 + ch * 8 + 2, cr1, [],
                lambda x, y: (2 * x + y) & 0xFF)
    pl = [[16 + (c * (219 if k == 0 else 224) + 127) // 255 for c in pl[k]] for k in range(3)]
    want = uyvy([[pl[k][(y + 2) * 64 + x + 4] for y in range(28) for x in range(48)]
                 for k in range(3)], 48, 28)
    check('VI 2:1 skip (camera x = 2 x), TC_Y [31:30] 2: 16..235',
          v.qt.read(A1, 48 * 28 * 2), want)
    v.w(cfg, 1 << 4)
    v.w(0x6408, 0)


def md_count(v, ch, ns):
    """MD frames of channel ch (its GAU trailer) in ns."""
    b = ch * STRIDE
    GAU, EVT = BUF + 0x70000, BUF + 0x71000
    v.w(b + L(0x13C), 16 | 16 << 8 | 1 << 16 | 1 << 24)
    v.w(b + L(0x1F0), GAU)
    v.w(b + L(0x1F8), EVT)
    v.w(0x6438, 1 << ch)
    v.w(0x6630, 1 << ch)
    v.step_until(lambda: bool(v.r(0x6630) & 1 << ch))
    n0 = v.qt.readl(GAU + 4 * 32)
    v.step(ns)
    n = v.qt.readl(GAU + 4 * 32) - n0
    v.w(0x6438, 0)
    return n


def test_vi_timing(v):
    print('nvt-vcap316: VI timing, the input standard, fields')
    ch = 3
    b = ch * STRIDE
    cfg = VI_CFG(ch)
    v.w(0x6404, 1 << 24)
    v.w(0x6408, 1 << ch)
    v.w(cfg, 1 << 4)
    v.w(cfg + 4, 240 << 16 | 320)
    check('progressive, no receiver: the fps property, 25 frames a second',
          md_count(v, ch, 1000000000) in (24, 25, 26), True)
    v.w(cfg, 0)
    check('interlaced, 240 lines a field: NTSC, 30 frames',
          md_count(v, ch, 1000000000) in (29, 30, 31), True)
    v.w(cfg + 4, 288 << 16 | 720)
    check('interlaced, 288 lines: PAL, 25 frames',
          md_count(v, ch, 1000000000) in (24, 25, 26), True)
    # a field at a time: ADDR0 at the first field, ADDR1 and the frame end
    # with the second
    v.w(cfg + 4, 240 << 16 | 320)
    v.w(b + L(0x68), 0)                     # no crop, no scaler
    v.w(b + L(0x6C), 0)
    v.w(b + 0x08, 0)
    F0, F1 = BUF + 0x72000, BUF + 0x73000
    v.qt.write(F0, b'\xee' * 0x100)
    v.qt.write(F1, b'\xee' * 0x100)
    v.slot(0x78, 0, ctrl_reg(0, ch, 0x3, b))
    v.ww16(b + L(0x238), 0x78 * 8)
    v.ww16(b + L(0x230), 0x78 * 8)
    frame_list(v, ch, 0, 0x178, 0x188, 0x78, 0x79, F0, 0, 0, 0x0002, 16, 2,
               addr1=F1)
    v.w(0x663C, 0xFFFFFFFF)
    v.step_until(lambda: v.rw16(b + L(0x238)) == 0x79 * 8, quantum=500000)
    v.step(8000000)
    check('8 ms after the load: nothing yet', (v.qt.read(F0, 2), v.qt.read(F1, 2)),
          (b'\xee' * 2, b'\xee' * 2))
    v.step(10000000)
    check('18 ms (a field is 16.7 ms): field 0 in ADDR0, field 1 not yet, '
          'no frame end', (v.qt.read(F0, 2) != b'\xee' * 2, v.qt.read(F1, 2),
                           v.r(0x663C) >> ch & 1), (True, b'\xee' * 2, 0))
    v.step(16000000)
    check('34 ms: field 1 in ADDR1 (frame line 1), field 0 frame line 0, '
          'the frame ends', (v.qt.read(F1, 2)[1], v.qt.read(F0, 2)[1],
                             v.r(0x663C) >> ch & 1), (1, 0, 1))
    v.w(cfg, 1 << 4)
    v.w(0x6408, 0)


# ---- the AHD receiver on I2C 1 (nvt-i2c at 0x2_F01D0000, SPI 42) ----------

I2C1 = 0x2F01D0000
I2C_DT, I2C_DR, I2C_BERR = 1 << 4, 1 << 5, 1 << 6


def i2c_chunk(qt, n, data=None, start=False, stop=False, nack=False):
    """nvtim_set_data / nvtim_set_rxconfig: one chunk of n bytes."""
    cfg = n << 16
    if start:
        cfg |= 1 << 8
    if stop:
        cfg |= 1 << (12 + n - 1)
    if nack:
        cfg |= 1 << (4 + n - 1)
    qt.writel(I2C1 + 0x04, 0xFFFFFFFF)
    qt.writel(I2C1 + 0x08, cfg)
    if data is not None:
        qt.writel(I2C1 + 0x10, data)
    qt.writel(I2C1 + 0x00, qt.readl(I2C1 + 0x00) | (1 << 3))
    return qt.readl(I2C1 + 0x04)


def i2c_wr(qt, addr, payload, stop=True):
    """Address + payload in four-byte chunks; the last chunk's status."""
    stream = bytes([addr << 1]) + bytes(payload)
    for i in range(0, len(stream), 4):
        part = stream[i:i + 4]
        sts = i2c_chunk(qt, len(part), int.from_bytes(part, 'little'),
                        start=i == 0, stop=i + 4 >= len(stream) and stop)
        if sts & I2C_BERR:
            break
    return sts


def i2c_rd1(qt, addr):
    """XmVideo's read: the register number was just written (no STOP);
    repeated START, the address, one byte."""
    sts = i2c_chunk(qt, 2, addr << 1 | 1, start=True, stop=True, nack=True)
    if sts & I2C_BERR:
        return None
    return (qt.readl(I2C1 + 0x10) >> 8) & 0xFF


def ahd_reg(qt, addr, reg):
    if i2c_wr(qt, addr, [reg], stop=False) & I2C_BERR:
        return None
    return i2c_rd1(qt, addr)


def nvp_read(qt, bank, reg, addr=0x30):
    i2c_wr(qt, addr, [0xFF, bank])
    return ahd_reg(qt, addr, reg)


def test_ahd_ids(qemu):
    print('AHD receiver on I2C 1: ahd=nvp6158c (ahd-cameras default 1)')
    qt = QTest(qemu, 'nt98331,ahd=nvp6158c')
    try:
        qt.writel(I2C1 + 0x00, 2)
        qt.writel(I2C1 + 0x00, 0x1473)
        check('TP28xx at 0x44 (8-bit 0x88): no ACK',
              bool(i2c_wr(qt, 0x44, [0x40, 0]) & I2C_BERR), True)
        check('bank 0 0xF4: chip ID 0xA0 (NVP6158C)', nvp_read(qt, 0, 0xF4), 0xA0)
        check('bank 0 0xA8: no video on channels 1..3',
              nvp_read(qt, 0, 0xA8), 0x0E)
        check('bank 0x13 0xF0..0xF3: format codes (0x31 AHD 1080p25)',
              [nvp_read(qt, 0x13, 0xF0 + c) for c in range(4)],
              [0x31, 0xFF, 0xFF, 0xFF])
        check('bank 5+ch 0xF0: the format code again',
              [nvp_read(qt, 5 + c, 0xF0) for c in range(4)],
              [0x31, 0xFF, 0xFF, 0xFF])
        i2c_wr(qt, 0x30, [0xFF, 0x01, ])
        i2c_wr(qt, 0x30, [0xC0, 0x10, 0x32])
        check('writes read back (bank 1 0xC0, 0xC1, auto-increment)',
              (nvp_read(qt, 1, 0xC0), nvp_read(qt, 1, 0xC1)), (0x10, 0x32))
        check('0xFF reads the bank', ahd_reg(qt, 0x30, 0xFF), 0x01)
        check('nothing at 0x31 (the second chip address 0x62)',
              bool(i2c_wr(qt, 0x31, [0xFF, 0]) & I2C_BERR), True)
    finally:
        qt.close()
    qt = QTest(qemu, 'nt98331,ahd=nvp6158,ahd-cameras=0x5',
               ['-global', 'nvp6158.format=0x21'])
    try:
        qt.writel(I2C1 + 0x00, 2)
        qt.writel(I2C1 + 0x00, 0x1473)
        check('ahd=nvp6158: ID 0xA1', nvp_read(qt, 0, 0xF4), 0xA1)
        check('ahd-cameras=5: 0xA8 = 0x0A', nvp_read(qt, 0, 0xA8), 0x0A)
        check('format=0x21 (720p25) on channels 0 and 2',
              [nvp_read(qt, 0x13, 0xF0 + c) for c in range(4)],
              [0x21, 0xFF, 0x21, 0xFF])
    finally:
        qt.close()
    qt = QTest(qemu, 'nt98331,ahd=tp2830')
    try:
        qt.writel(I2C1 + 0x00, 2)
        qt.writel(I2C1 + 0x00, 0x1473)
        i2c_wr(qt, 0x44, [0x40, 0])
        check('ahd=tp2830: 0xFF, 0xFD at 0x44 = 0x30, 0x00 (TP2830)',
              (ahd_reg(qt, 0x44, 0xFF), ahd_reg(qt, 0x44, 0xFD)), (0x30, 0x00))
        check('no NVP61xx at 0x30',
              bool(i2c_wr(qt, 0x30, [0xFF, 0]) & I2C_BERR), True)
    finally:
        qt.close()
    qt = QTest(qemu, 'nt98331')
    try:
        qt.writel(I2C1 + 0x00, 2)
        qt.writel(I2C1 + 0x00, 0x1473)
        check('no board tree (ahd=auto): no receiver at 0x30',
              bool(i2c_wr(qt, 0x30, [0xFF, 0]) & I2C_BERR), True)
    finally:
        qt.close()


def test_ahd_capture(qemu):
    print('AHD receiver -> capture: VI0 time slots 0 / 1')
    qt = QTest(qemu, 'nt98331,ahd=nvp6158c')
    try:
        v = Vcap(qt)
        qt.writel(I2C1 + 0x00, 2)
        qt.writel(I2C1 + 0x00, 0x1473)
        # port 0 sends channel 0 in slot 0, channel 1 in slot 1
        i2c_wr(qt, 0x30, [0xFF, 0x01])
        i2c_wr(qt, 0x30, [0xC0, 0x10])
        W, H = 16, 2
        v.w(0x645C, 0)
        for ch, buf in ((0, BUF), (1, BUF + 0x1000)):
            b = ch * 0x240
            v.w(VI_CFG(ch), 1 << 4)
            v.w(VI_CFG(ch) + 4, H << 16 | W)
            v.slot(0x40 + ch * 4, 0, ctrl_reg(0, ch, 0x3, b))
            v.ww16(b + 0x238, (0x40 + ch * 4) * 8)
            v.ww16(b + 0x230, (0x40 + ch * 4) * 8)
            frame_list(v, ch, 0, 0x100 + ch * 0x10, 0x180 + ch * 0x10,
                       0x40 + ch * 4, 0x42 + ch * 4, buf, 0, 0, 0x0002, W, H)
        v.w(0x6408, 3)
        v.w(0x6404, 1 << 24)
        v.w(0x663C, 0xFFFFFFFF)
        v.step_until(lambda: v.r(0x663C) & 3 == 3)
        f0, f1 = v.qt.read(BUF, 8), v.qt.read(BUF + 0x1000, 8)
        check('channel 0 (camera 0): the pattern, Cb 0x40',
              (f0[0], f0[1], f0[3]), (0x40, 0, 1))
        check('channel 1 (slot 1: channel 1, no camera): black',
              f1, bytes([0x80, 0x10] * 4))
        check('the camera\'s format 0x31 (1080p25): 25 frames a second',
              md_count(v, 0, 1000000000) in (24, 25, 26), True)
    finally:
        qt.close()
    qt = QTest(qemu, 'nt98331,ahd=nvp6158c', ['-global', 'nvp6158.format=0x30'])
    try:
        v = Vcap(qt)
        v.w(VI_CFG(0), 1 << 4)
        v.w(VI_CFG(0) + 4, 2 << 16 | 16)
        v.w(0x6408, 1)
        v.w(0x6404, 1 << 24)
        check('format 0x30 (1080p30): 30 frames a second',
              md_count(v, 0, 1000000000) in (29, 30, 31), True)
    finally:
        qt.close()


# ---- NA51068: the AHB boards' NVP6158Cs on FTIIC010 -> XCAP pads -> VIs ----

N68_I2C = [0xFE300000 + 0x20000 * n for n in range(6)]
N68_TOP_MUX = 0xFE0300C0        # TOP_VCAP_MUX: a nibble a VI


def ft_byte(qt, base, data=None, start=False, stop=False, nak=False):
    """One FTIIC010 transfer (TB_EN): SR, then cleared."""
    if data is not None:
        qt.writel(base + 0x0C, data)
    cr = 0x2 | 0x4 | 0x80 | (1 << 9) | (1 << 10)
    cr |= (0x10 if start else 0) | (0x20 if stop else 0) | \
        (0x40 if nak else 0)
    qt.writel(base, cr)
    sr = qt.readl(base + 0x04)
    qt.writel(base + 0x04, sr)
    return sr


def ft_wr(qt, base, addr, payload):
    """fvideo's write (and a bank select): False when nobody answers."""
    if ft_byte(qt, base, addr << 1, start=True) & 0x40:
        return False
    for i, b in enumerate(payload):
        ft_byte(qt, base, b, stop=i == len(payload) - 1)
    return True


def ft_rd(qt, base, addr, reg):
    if ft_byte(qt, base, addr << 1, start=True) & 0x40:
        return None
    ft_byte(qt, base, reg)
    ft_byte(qt, base, addr << 1 | 1, start=True)
    ft_byte(qt, base, nak=True, stop=True)
    return qt.readl(base + 0x0C) & 0xFF


def nvp68_read(qt, base, addr, bank, reg):
    ft_wr(qt, base, addr, [0xFF, bank])
    return ft_rd(qt, base, addr, reg)


def nvp68_sofia_ports(qt, base, addr):
    """What the AHB80N16T-LM-V2's Sofia (NVP6158_OUTMODE 3) writes to each
    chip: every port 4-mux, slots 0..3 = channels 0..3 (0x98, 0xBA), mux
    and clock words, port 1 (VPORT B) enabled."""
    ft_wr(qt, base, addr, [0xFF, 0x01])
    for port in range(4):
        ft_wr(qt, base, addr, [0xC0 + 2 * port, 0x98])
        ft_wr(qt, base, addr, [0xC1 + 2 * port, 0xBA])
        ft_wr(qt, base, addr, [0xC8 + port // 2, 0x88 if port & 1 else 0x08])
        ft_wr(qt, base, addr, [0xCC + port, 0x57])
        ft_wr(qt, base, addr, [0xCA, 0x22])


def nvp68_mh_ports(qt, base, addr):
    """What the AHB80N04R-MH's Sofia (NVP6158_OUTMODE 11, 5M_N) writes to
    chip 0: ports 1 and 2 in 2-mux, inputs 0 / 1 (0x10) and 2 / 3 (0x32);
    VPORT B and C enabled (0xCA = 0x66)."""
    ft_wr(qt, base, addr, [0xFF, 0x01])
    for port, slots in ((0, 0x10), (1, 0x10), (2, 0x32), (3, 0x32)):
        ft_wr(qt, base, addr, [0xC0 + 2 * port, slots])
        ft_wr(qt, base, addr, [0xC1 + 2 * port, slots])
        ft_wr(qt, base, addr, [0xC8 + port // 2, 0x22 if port & 1 else 0x02])
        ft_wr(qt, base, addr, [0xCC + port, 0x57])
    ft_wr(qt, base, addr, [0xCA, 0x66])


VI_CTRL_2CH_DUALEDGE = 0x00080042   # VI_CTRL as HDAL leaves it: TDM 2
VI_CTRL_4CH_MUX = 0x00080041


def capture68(v, chans, W=16, H=2):
    """One YUV422 progressive frame on path 0 of each channel; its first
    eight bytes (Cb Y Cr Y ...) by channel."""
    for i, ch in enumerate(chans):
        b = ch * STRIDE
        park = 0x40 + ch * 4
        v.w(VI_CFG(ch), 1 << 4)
        v.w(VI_CFG(ch) + 4, H << 16 | W)
        v.slot(park, 0, ctrl_reg(0, ch, 0x3, b))
        v.ww16(b + L(0x238), park * 8)
        v.ww16(b + L(0x230), park * 8)
        frame_list(v, ch, 0, 0x200 + ch * 0x10, 0x300 + ch * 0x10, park,
                   park + 2, BUF + i * 0x1000, 0, 0, 0x0002, W, H)
    mask = sum(1 << ch for ch in chans)
    v.w(0x645C, 0)
    v.w(0x6408, mask)
    v.w(0x6404, 1 << 24)
    v.w(0x663C, 0xFFFFFFFF)
    v.step_until(lambda: v.r(0x663C) & mask == mask)
    return {ch: v.qt.read(BUF + i * 0x1000, 8) for i, ch in enumerate(chans)}


def cam_px(cam, n=None):
    """The start of a camera's line 0: Cb, Y 0, (Cr = the frame), Y 1."""
    return (0x40 + cam * 8, 0, 1)


BLACK = bytes([0x80, 0x10] * 4)


def px(f):
    return (f[0], f[1], f[3])


def test_ahd68(qemu_arm):
    na51068(True)
    print('nt98323 (AHB80N16T-LM-V2): four NVP6158Cs on FTIIC010 0')
    qt = QTest(qemu_arm, 'nt98323,ahd-cameras=0x8421')
    try:
        i2c = N68_I2C[0]
        check('0x30..0x33: chip ID 0xA0 each',
              [nvp68_read(qt, i2c, 0x30 + k, 0, 0xF4) for k in range(4)],
              [0xA0] * 4)
        check('nothing at 0x34',
              ft_wr(qt, i2c, 0x34, [0xFF, 0]), False)
        check('ahd-cameras=0x8421: chip k has a camera on its input k '
              '(bank 0 0xA8)',
              [nvp68_read(qt, i2c, 0x30 + k, 0, 0xA8) for k in range(4)],
              [0x0E, 0x0D, 0x0B, 0x07])
        check('format codes of chip 1 (bank 0x13 0xF0..0xF3)',
              [nvp68_read(qt, i2c, 0x31, 0x13, 0xF0 + c) for c in range(4)],
              [0xFF, 0x31, 0xFF, 0xFF])
        for k in range(4):
            nvp68_sofia_ports(qt, i2c, 0x30 + k)
        v = Vcap(qt)
        f = capture68(v, [0, 1, 5, 6, 9, 10, 15])
        # 4-mux (0xC8 / 0xC9 nibble 8), 0x98 / 0xBA: slots 0..3 are inputs
        # 0, 2, 1, 3
        check('VCAP ch 0 = chip 0 slot 0, input 0 (XCAP 0): Cb 0x40',
              px(f[0]), cam_px(0))
        check('ch 1 = chip 0 slot 1, input 2, no camera: black', f[1], BLACK)
        check('ch 5 = chip 1 slot 1 (XCAP 1), input 2: black; ch 6 = slot '
              '2, input 1: camera 5, Cb 0x68', (f[5], px(f[6])),
              (BLACK, cam_px(5)))
        check('ch 9 = chip 2 slot 1, input 2 (XCAP 2): camera 10; ch 10 '
              '(input 1) black', (px(f[9]), f[10]), (cam_px(10), BLACK))
        check('ch 15 = chip 3 slot 3, input 3 (XCAP 3): camera 15',
              px(f[15]), cam_px(15))
        # chip 1 sends its inputs in another order: 0xC2 0xAB, 0xC3 0x89 put
        # input 3 / 1 / 2 / 0 in slots 0..3
        ft_wr(qt, i2c, 0x31, [0xFF, 0x01])
        ft_wr(qt, i2c, 0x31, [0xC2, 0xAB])
        ft_wr(qt, i2c, 0x31, [0xC3, 0x89])
        f = capture68(v, [5, 6])
        check('chip 1 port 1 reordered: ch 5 (slot 1) its camera 5, ch 6 '
              '(slot 2, input 2) black', (px(f[5]), f[6]), (cam_px(5), BLACK))
        # the TOP mux: VI 2 from XCAP 0, VI 3 from XCAP 1; VI 0 a BT.1120 pair
        qt.writel(N68_TOP_MUX, 0x1102)
        f = capture68(v, [0, 8, 13])
        check('TOP 0xC0 VI 0 = 2 (the XCAP0_1 pair), BT.656 on it: port 0 '
              'reads XCAP 0, camera 0', px(f[0]), cam_px(0))
        check('VI 2 = 1: ch 8 is XCAP 0 slot 0, camera 0', px(f[8]),
              cam_px(0))
        check('VI 3 = 1: ch 13 is XCAP 1 slot 1 (reordered: camera 5)',
              px(f[13]), cam_px(5))
        qt.writel(N68_TOP_MUX, 0)
        f = capture68(v, [8])
        check('TOP 0xC0 back to 0: ch 8 is chip 2 input 0 (no camera)',
              f[8], BLACK)
    finally:
        qt.close()
    print('nt98323: ahd-xcap, no decoder on a pad')
    qt = QTest(qemu_arm, 'nt98323,ahd-cameras=0xFFFF,ahd-xcap=0xFFFF3101')
    try:
        for k in range(4):
            nvp68_sofia_ports(qt, N68_I2C[0], 0x30 + k)
        v = Vcap(qt)
        f = capture68(v, [2, 7, 9, 12])
        check('ahd-xcap=0xFFFF3101: ch 2 chip 0 slot 2 (input 1), ch 7 chip '
              '3 input 3, ch 9 / 12 no decoder on XCAP 2 / 3',
              (px(f[2]), px(f[7]), f[9], f[12]),
              (cam_px(1), cam_px(15), BLACK, BLACK))
    finally:
        qt.close()
    print('nt98321 board=ahb88n04r-lm: one NVP6158C on FTIIC010 1, port 1 '
          'on XCAP 0')
    qt = QTest(qemu_arm, 'nt98321,board=ahb88n04r-lm,ahd-cameras=0x11')
    try:
        i2c = N68_I2C[1]
        check('0x30: NVP6158C; nothing at 0x31 / 0x32 (a 4-channel DVR, one '
              'decoder)', (nvp68_read(qt, i2c, 0x30, 0, 0xF4),
                           ft_wr(qt, i2c, 0x31, [0xFF, 0]),
                           ft_wr(qt, i2c, 0x32, [0xFF, 0])), (0xA0, False, False))
        check('nothing on FTIIC010 0', ft_wr(qt, N68_I2C[0], 0x30,
                                             [0xFF, 0]), False)
        check('ahd-cameras 0x11: chip 0 0xA8 = 0x0E (the second chip\'s bit '
              'has no chip)', nvp68_read(qt, i2c, 0x30, 0, 0xA8), 0x0E)
        nvp68_sofia_ports(qt, i2c, 0x30)
        v = Vcap(qt)
        f = capture68(v, [0, 4, 8])
        check('ch 0 camera 0; ch 4 (XCAP 1) and ch 8 (XCAP 2): no decoder, '
              'black', (px(f[0]), f[4], f[8]), (cam_px(0), BLACK, BLACK))
    finally:
        qt.close()
    print('nt98321 board=ahb88n04r-lm: its Sofia (HWID model 0x10B) drives '
          'chip 0 port 1 in 4-mux')
    qt = QTest(qemu_arm, 'nt98321,board=ahb88n04r-lm,ahd-cameras=0xB')
    try:
        nvp68_sofia_ports(qt, N68_I2C[1], 0x30)
        v = Vcap(qt)
        v.w(0x6000, VI_CTRL_4CH_MUX)
        f = capture68(v, [0, 1, 2, 3])
        check('ch 0..3 = inputs 0, 2 (no camera), 1, 3: the order its channel '
              'table assumes (CAM03 / CAM01 / CAM04 / CAM02)',
              (px(f[0]), f[1], px(f[2]), px(f[3])),
              (cam_px(0), BLACK, cam_px(1), cam_px(3)))
    finally:
        qt.close()
    print('nt98321 (AHB80N04R-MH): one decoder, ports 1 / 2, 2-mux, on '
          'XCAP 0 / 1')
    qt = QTest(qemu_arm, 'nt98321,ahd-cameras=0xFB')
    try:
        i2c = N68_I2C[1]
        check('0x30: NVP6158C; nothing at 0x31 (a 4-channel DVR, one '
              'decoder)', (nvp68_read(qt, i2c, 0x30, 0, 0xF4),
                           ft_wr(qt, i2c, 0x31, [0xFF, 0])), (0xA0, False))
        nvp68_mh_ports(qt, i2c, 0x30)
        v = Vcap(qt)
        v.w(0x647C, 0xE3E3)     # port 1 on its own clock, as Sofia leaves it
        v.w(0x6000, VI_CTRL_2CH_DUALEDGE)
        v.w(0x6028, VI_CTRL_2CH_DUALEDGE)
        f = capture68(v, [0, 2, 4, 6])
        check('2CH_DUALEDGE: ch 0 / 2 are port 1 slots 0 / 1 (inputs 0, 1), '
              'ch 4 / 6 port 2 (input 2 without a camera, input 3)',
              (px(f[0]), px(f[2]), f[4], px(f[6])),
              (cam_px(0), cam_px(1), BLACK, cam_px(3)))
        v.w(0x6000, VI_CTRL_4CH_MUX)
        f = capture68(v, [0, 1, 2])
        check('VI 0 in 4CH_MUX: ch n is slot n (a 2-mux port, 0x10 0x10: '
              'inputs 0 1 0)', (px(f[0]), px(f[1]), px(f[2])),
              (cam_px(0), cam_px(1), cam_px(0)))
    finally:
        qt.close()
    print('nt98323 board=nbd80n32ra-kl / ahd=none: no decoder, the pattern')
    for opt in ('nt98323,board=nbd80n32ra-kl', 'nt98323,ahd=none'):
        qt = QTest(qemu_arm, opt)
        try:
            check('%s: nothing at 0x30' % opt,
                  ft_wr(qt, N68_I2C[0], 0x30, [0xFF, 0]), False)
            v = Vcap(qt)
            f = capture68(v, [0, 6])
            check('%s: every channel its own camera' % opt,
                  (px(f[0]), px(f[6])), (cam_px(0), cam_px(6)))
        finally:
            qt.close()
    na51068(False)



def capture68_fmt(v, chans, fmt):
    """capture68 with VI_CH_CFG [2:0] = fmt (1: BT.1120) on the channels."""
    for ch in chans:
        v.w(VI_CFG(ch), 1 << 4 | fmt)
    old = v.w
    v.w = lambda off, val: old(off, val | fmt) if off in \
        [VI_CFG(c) for c in chans] else old(off, val)
    try:
        return capture68(v, chans)
    finally:
        v.w = old


def test_ahd68_ports(qemu_arm):
    """The VI's ports as NA51068's vcap316 programs them: VI_CTRL's TDM mode
    picks which time slot of which port a channel is, 0x647C port 1's clock
    (bits 1, 6) and data (bits 2, 5: the pair's high byte) sources; a
    BT.1120 channel needs the high byte. The AHB80N04R-MH's Sofia: one
    NVP6158C, ports 1 and 2 in 2-mux, VI 0 / 1 in 2CH_DUALEDGE."""
    na51068(True)
    print('nt98321 (AHB80N04R-MH): Sofia\'s 2-mux dual-edge ports, TDM modes, '
          'BT.1120 pairs')
    qt = QTest(qemu_arm, 'nt98321,ahd-cameras=0xF')
    try:
        i2c, a = N68_I2C[1], 0x30
        ft_wr(qt, i2c, a, [0xFF, 0x01])
        for r, val in ((0xC0, 0x10), (0xC1, 0x10), (0xC2, 0x10), (0xC3, 0x10),
                       (0xC4, 0x32), (0xC5, 0x32), (0xC6, 0x32), (0xC7, 0x32),
                       (0xC8, 0x22), (0xC9, 0x22), (0xCA, 0x66),
                       (0xCC, 0x57), (0xCD, 0x57), (0xCE, 0x57),
                       (0xCF, 0x57)):
            ft_wr(qt, i2c, a, [r, val])
        v = Vcap(qt)
        v.w(0x6000, 0x80042)            # VI 0: 2CH_DUALEDGE, chid in EAV
        v.w(0x6028, 0x80042)            # VI 1
        v.w(0x647C, 0xE3E3)             # Sofia's: port 1 on clock 2, dat2
        f = capture68(v, [0, 2, 4, 6])
        check('dual edge: ch 0 / 2 the rising / falling edge of XCAP 0 '
              '(port 1: inputs 0, 1), ch 4 / 6 of XCAP 1 (port 2: 2, 3)',
              [px(f[c]) for c in (0, 2, 4, 6)],
              [cam_px(0), cam_px(1), cam_px(2), cam_px(3)])
        v.w(0x647C, 0x8181)
        f = capture68(v, [2, 6])
        check('0x647C without port 1\'s clock (bits 1, 6): port 1 latches '
              'the rising edge too, ch 2 / 6 repeat ch 0 / 4',
              (px(f[2]), px(f[6])), (cam_px(0), cam_px(2)))
        v.w(0x6000, 0x80045)            # VI 0: 4CH_2P_MUX
        v.w(0x647C, 0x81A5)             # port 1 the pair's high byte
        f = capture68(v, [0, 1, 2, 3])
        check('4CH_2P_MUX, port 1 the high byte (bits 2, 5): ch 0 / 1 XCAP 0 '
              'slots 0 / 1, ch 2 / 3 XCAP 1\'s',
              [px(f[c]) for c in range(4)],
              [cam_px(0), cam_px(1), cam_px(2), cam_px(3)])
        v.w(0x647C, 0x8181)
        f = capture68(v, [2, 3])
        check('without: port 1 reads XCAP 0 again', (px(f[2]), px(f[3])),
              (cam_px(0), cam_px(1)))
        v.w(0x6000, 0x80043)            # VI 0: 2CH_MUX
        f = capture68(v, [0, 2])
        check('2CH_MUX: ch 0 / 2 slots 0 / 1 of port 0',
              (px(f[0]), px(f[2])), (cam_px(0), cam_px(1)))
        v.w(0x6000, 0x80040)
        v.w(0x647C, 0x81A5)
        f = capture68_fmt(v, [0], 1)
        check('a BT.1120 channel on the pair: the receivers send BT.656, '
              'black', f[0], BLACK)
    finally:
        qt.close()
    print('nt98323 ahd=none: a BT.1120 VI and its high byte')
    qt = QTest(qemu_arm, 'nt98323,ahd=none')
    try:
        v = Vcap(qt)
        v.w(0x647C, 0x24)
        f = capture68_fmt(v, [0], 1)
        check('0x647C port 1 the pair\'s high byte: the channel\'s pattern',
              px(f[0]), cam_px(0))
        v.w(0x647C, 0)
        f = capture68_fmt(v, [0], 1)
        check('without it (port 1 on port 0\'s byte): no BT.1120, black',
              f[0], BLACK)
        f = capture68_fmt(v, [0], 7)
        check('the dual-edge BT.1120 format (7) too', f[0], BLACK)
    finally:
        qt.close()
    na51068(False)


def tp2830_app_4mux(wr):
    """The App's Techpoint output setup in 4-mux: 0xF6..0xF9 = 0x10 (slots
    0 / 1: channels 0 / 1), 0x50..0x53 = 0xB2 (slots 2 / 3: 2 / 3)."""
    for p in range(4):
        wr([0xF6 + p, 0x10])
        wr([0x50 + p, 0xB2])


def test_tp2830_capture(qemu, qemu_arm):
    print('ahd=tp2830 -> capture: the port mux 0xF6 + port / 0x50 + port')
    qt = QTest(qemu, 'nt98331,ahd=tp2830,ahd-cameras=0xB')
    try:
        qt.writel(I2C1 + 0x00, 2)
        qt.writel(I2C1 + 0x00, 0x1473)
        tp2830_app_4mux(lambda b: i2c_wr(qt, 0x44, b))
        v = Vcap(qt)
        f = capture68(v, [0, 1, 2, 3])
        check('nt98331 4-mux port 0: ch 0, 1, 3 cameras 0, 1, 3; ch 2 '
              '(no camera) black',
              (px(f[0]), px(f[1]), f[2], px(f[3])),
              (cam_px(0), cam_px(1), BLACK, cam_px(3)))
        i2c_wr(qt, 0x44, [0xF6, 0x01])          # slots 0 / 1 swapped
        f = capture68(v, [0, 1])
        check('0xF6 = 0x01: ch 0 camera 1, ch 1 camera 0',
              (px(f[0]), px(f[1])), (cam_px(1), cam_px(0)))
    finally:
        qt.close()
    na51068(True)
    qt = QTest(qemu_arm, 'nt98323,ahd=tp2830,ahd-cameras=0x7')
    try:
        i2c = N68_I2C[0]
        tp2830_app_4mux(lambda b: ft_wr(qt, i2c, 0x44, b))
        ft_wr(qt, i2c, 0x44, [0x51, 0x23])      # port 1 slots 2 / 3: 3, 2
        v = Vcap(qt)
        f = capture68(v, [0, 1, 2, 3, 4])
        check('nt98323 XCAP 0 = port 1: ch 0, 1 cameras 0, 1; ch 2 (slot 2: '
              'channel 3, no camera) black; ch 3 camera 2; ch 4 (XCAP 1, '
              'no second chip) black',
              (px(f[0]), px(f[1]), f[2], px(f[3]), f[4]),
              (cam_px(0), cam_px(1), BLACK, cam_px(2), BLACK))
    finally:
        qt.close()
    na51068(False)


def test_async(qemu):
    """The paths' pixel work on nvt-vcap316's worker (async=on, the
    default) writes the same bytes as in the field's timer (async=off):
    the link-list, MD and pipeline tests' frames (4:2:2, 4:2:0, SCE,
    borders, interlaced fields, masks, scaling, range conversion), their
    STATUS slots and MD buffers, run under each."""
    global failures
    print('nvt-vcap316: the pixel work off the big lock, the same bytes')
    dumps = []
    for extra in ([], ['-global', 'nvt-vcap316.async=off']):
        qt = QTest(qemu, 'nt98331', extra)
        try:
            v = Vcap(qt)
            test_tick_and_timers(v)
            test_lli(v)
            test_md(v)
            test_pipeline(v)
            dumps.append((qt.read(BUF, 0x80000),
                          qt.read(V + LLI, 0x1000),
                          [v.r(o) for o in range(0x6600, 0x6680, 4)]))
        finally:
            qt.close()
    check('async on and off: frames and MD buffers (512 KiB), LLI slots, '
          'flags byte-identical',
          [dumps[0][k] == dumps[1][k] for k in range(3)], [True] * 3)
    check('the frames were written (not all zero)',
          dumps[0][0].count(0) < len(dumps[0][0]), True)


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
                test_md(v)
                test_pipeline(v)
                test_vi_timing(v)
        finally:
            qt.close()
    qt = QTest(args.qemu, 'nt98331')
    try:
        test_md_params(Vcap(qt))
    finally:
        qt.close()
    na51068(True)
    for machine in ('nt98323', 'nt98321'):
        # the pattern of every channel: no AHD decoders (test_ahd68 has them)
        qt = QTest(args.qemu_arm, machine + ',ahd=none')
        try:
            v = Vcap(qt)
            print('%s:' % machine)
            test_tick_and_timers(v)
            test_lli(v)
            test_md(v)
            test_pipeline(v)
        finally:
            qt.close()
    na51068(False)
    test_tamper(args.qemu)
    test_picture(args.qemu)
    test_ahd_ids(args.qemu)
    test_ahd_capture(args.qemu)
    test_ahd68(args.qemu_arm)
    test_ahd68_ports(args.qemu_arm)
    test_tp2830_capture(args.qemu, args.qemu_arm)
    test_async(args.qemu)
    print('%d failure(s)' % failures)
    sys.exit(1 if failures else 0)


if __name__ == '__main__':
    main()
