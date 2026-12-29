#!/usr/bin/env python3
"""Drive the ak-isp model (the Anyka ISP2) the way OpenIPC's kernel does, on
EV300 (ak_camera.c over ak39_isp2.c) and on EV200 (ak-cam), and check what
lands in the buffers -- including what the EV300 release kernel gets wrong.

No guest: QEMU runs the machine under qtest and this script plays the
driver (branch anyka-ak3918ev300 of OpenIPC's kernel, release b0956f0):

  - the JX-F37 on I2C 0 at 0x40 answers 0x0F / 0x37 at 0x0A / 0x0B, and
    nothing while GPIO 79 (its reset on the PE3020-W) is driven low, as
    f22_set_power_on() does it;
  - the EV300 register table (3540 bytes, blocks 4 / 5 at 3188 / 3396),
    the buffer enables at the top of the interrupt-enable register counting
    down, 0x7 << MAIN_UV_MODE, the sub picture at main + w * h * 3 / 2 and
    its size from block 4 word 50 (what VIDIOC_S_PARM raw {1, w, h} sets):
    NV12 frames in buffer 1 then 2, STATUS naming the next buffer;
  - the crop: unset (the release kernel without VIDIOC_S_CROP), nothing
    is written but the frame completes; half the frame, the right half is
    scaled up;
  - the table is fetched at REG_UPDATE, not when the frame is written;
  - UV_MODE clear gives I420 at the U and V addresses;
  - a sensor held in reset, or never set up, sends no frames;
  - EV200: enables in GEN_CTRL, its smaller table, I420, and a sub channel
    no wider than its 640-pixel scaler;
  - the AE statistics beside each frame (the raw histogram and its sum the
    in-kernel 3A reads, OpenIPC/majestic#420), at each buffer's address,
    and the picture, lit by "light" x the sensor's rows / VTS x gain;
  - the AK3918AV100's ISP (aspen) with the oQo ICF001's MIS4001: the
    statistics in the layout its vendor ak_isp.ko reads them (V0.2.43:
    raw, RGB and Y histograms 8-byte aligned, the AWB zones at word 1166),
    slot 0's address with the bits 31:30 the driver keeps, lit the same way.

    python3 qemu/tests/test-ak-isp.py [--qemu PATH]
"""
import argparse, os, struct, sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(__file__))
from qtest_harness import QTest  # noqa: E402

ISP = 0x20000000
I2C0 = 0x20150000
GPIO = 0x20170000
DDR = 0x80000000
TABLE = DDR + 0x00100000
BUF = [DDR + 0x00200000 + n * 0x40000 for n in range(4)]
W, H = 320, 240                 # the sensor window, and the main channel
SW, SH = 160, 120               # the sub channel
FRAME_NS = 40000000             # 25 fps

GEN_CTRL, STATUS, INTEN, DMA_TABLE, REG_UPDATE = 0x00, 0x10, 0x14, 0x18, 0x1C
ISP_ENABLE = 1 << 20
UV_MODES = 0x7 << 10

BARS = [(180, 128, 128), (168, 44, 136), (145, 147, 44), (133, 63, 52),
        (63, 193, 204), (51, 109, 212), (28, 212, 120), (16, 128, 128)]


class Layout:
    def __init__(self, ev300):
        self.ev300 = ev300
        self.size = 3540 if ev300 else 3424
        self.blk4 = 3188 if ev300 else 3152
        self.blk5 = 3396 if ev300 else 3292
        self.main_dst = 48 if ev300 else 31
        self.sub_dst = 50 if ev300 else 33
        self.bits = 13 if ev300 else 12
        self.frame_ctrl = 51 if ev300 else 34


class Table:
    """isp->area as ak39_isp2.c lays it out."""

    def __init__(self, lay):
        self.l = lay
        self.b = bytearray(lay.size)

    def put(self, off, v):
        struct.pack_into('<I', self.b, off, v & 0xffffffff)

    def crop(self, x, y, w, h):          # ak_isp_vi_set_crop()
        self.put(0, x | y << 16)
        self.put(4, w | h << 16)

    def size(self, sub, w, h):           # ak_isp_vo_set_*_channel_scale()
        word = self.l.sub_dst if sub else self.l.main_dst
        self.put(self.l.blk4 + 4 * word, w | h << self.l.bits)

    def frame_ctrl(self, v):             # _isp_set_pp_frame_ctrl(0xff,0xff,0)
        self.put(self.l.blk4 + 4 * self.l.frame_ctrl, v)

    def buffer(self, n, main, sub):      # ak_isp_vo_set_buffer_addr()
        m = [main, main + W * H, main + W * H * 5 // 4]
        s = [sub, sub + SW * SH, sub + SW * SH * 5 // 4]
        if n == 0:
            for i, a in enumerate(m + s):
                self.put(self.l.blk5 + 4 * (25 + i), a)
        else:
            for i in range(3):
                self.put(4 * (31 + 3 * i + n - 1), m[i])
                self.put(4 * (40 + 3 * i + n - 1), s[i])

    def load(self, q):
        q.write(TABLE, bytes(self.b))


def i2c_xfer(q, addr, data=b'', read=0):
    """i2c-ak39.c: one message, the address byte in CMD1."""
    if read:
        q.writel(I2C0 + 0x10, addr << 1 | 1)
        q.writel(I2C0 + 0x00, 1 << 14 | 1 << 13 | (read - 1) << 9)
        return q.readl(I2C0 + 0x20) & ((1 << 8 * read) - 1)
    q.writel(I2C0 + 0x20, int.from_bytes(data[:4], 'little'))
    q.writel(I2C0 + 0x10, addr << 1)
    q.writel(I2C0 + 0x00, 1 << 14 | (len(data) - 1) << 9)
    return None


def sensor_read(q, reg):
    i2c_xfer(q, 0x40, bytes([reg]))
    return i2c_xfer(q, 0x40, read=1)


def sensor_write(q, reg, v):
    i2c_xfer(q, 0x40, bytes([reg, v]))


def gpio79(q, level):
    """ak_sensor_set_pin_dir(79, 1); ak_sensor_set_pin_level(79, level)"""
    q.writel(GPIO + 0x08, q.readl(GPIO + 0x08) | 1 << 15)
    out = q.readl(GPIO + 0x14) & ~(1 << 15)
    q.writel(GPIO + 0x14, out | level << 15)


def f37_window(q, w, h):
    """The tuning's register list: 0x24..0x26 the output window."""
    sensor_write(q, 0x24, (w // 2) & 0xff)
    sensor_write(q, 0x25, h & 0xff)
    sensor_write(q, 0x26, (h >> 8) << 4 | (w // 2) >> 8)


STATS = DDR + 0x00300000        # a buffer's statistics, STAT_GAP apart
STAT_GAP = 0x2000                # the whole record is 0x10c0 bytes
STAT_WORDS = 257


def stat_addr(lay, t, n, a):        # _isp_vo_set_stat_addr()
    if n == 0:
        t.put(lay.blk5 + 4 * (34 if lay.ev300 else 31), a)
    else:
        t.put(4 * ((58 if lay.ev300 else 49) + n - 1), a)


def f37_exposure(q, lines, vts, gain_reg):
    """pCus_SetAEUSecs / pCus_SetFPS / pCus_SetAEGain"""
    sensor_write(q, 0x22, vts & 0xff)
    sensor_write(q, 0x23, vts >> 8)
    sensor_write(q, 0x01, lines & 0xff)
    sensor_write(q, 0x02, lines >> 8)
    sensor_write(q, 0x00, gain_reg)


def lit_luma(y, k):
    """The model's luma for pattern luma y lit by k (its header)."""
    v = min(max((y - 16) / 219.0, 0.0), 1.0) ** 2.2 * k
    return 16 + int(219 * min(v, 1.0) ** (1 / 2.2) + 0.5)


def gamma_words(lut):
    """ak_isp_vp_set_rgb_gamma_attr(): nodes 1..128, r | g << 10 | b << 20"""
    return [lut[i] | lut[i] << 10 | lut[i] << 20 for i in range(1, 129)]


def hlg_lut():
    """majestic's isp.hdr curve: the HLG OETF of 0.72 x^1.6 (cinema_curve.c)"""
    import math
    a, b = 0.17883277, 1 - 4 * 0.17883277
    c = 0.5 - a * math.log(4 * a)
    out = []
    for i in range(129):
        e = 0.72 * (i / 128) ** 1.6
        y = math.sqrt(3 * e) if e <= 1 / 12 else a * math.log(12 * e - b) + c
        out.append(max(0, min(1023, round(y * 1023))))
    return out


def gamma_luma(y, k, lut):
    """The model's luma for pattern luma y lit by k through the table's curve"""
    v = min(min(max((y - 16) / 219.0, 0.0), 1.0) ** 2.2 * k, 1.0)
    p = v * 128
    i = min(int(p), 127)
    out = (lut[i] + (lut[i + 1] - lut[i]) * (p - i)) / 1023.0
    return 16 + int(219 * min(max(out, 0.0), 1.0) + 0.5)


LAST_STATS = []                 # lit_frame()'s buffer 1 statistics, whole
STAT_ALL = 771 + 16 * 16 + 5 + 40   # through the AWB zones (16 MD rows)


def lit_frame(qemu, light, lines, vts, gain_reg, lut=None, effect=None, uv=False,
              wb=None, weights=None, weights2=None, mode2=1, crop=None):
    """One EV300 frame under \"light\" and that exposure: the statistics of
    buffer 1 (count, sum), main Y row 0 (or the UV row 0), and buffer 2's
    statistics after a second frame.  wb is (r, g, b) gains, 256 = 1x;
    weights the 8 x 16 AE zone weights; crop (x, y, w, h) the CUT window.
    LAST_STATS holds buffer 1's statistics through the AWB zones."""
    lay = Layout(True)
    q = QTest(qemu, 'ak3918ev300', ['-global', 'ak-isp.light=%d' % light])
    try:
        t = Table(lay)
        t.crop(*(crop or (0, 0, W, H)))
        t.size(False, W, H)
        t.frame_ctrl(0x0000FF)
        for n in range(2):
            t.buffer(n, BUF[n], BUF[n] + W * H * 3 // 2)
            stat_addr(lay, t, n, STATS + n * STAT_GAP)
        if effect:                  # ak_isp_vp_set_effect_attr()
            ya, yb, uva, uvb = effect
            blk3 = lay.blk4 - 168
            t.put(blk3 + 40 * 4, ya | (yb & 0xFF) << 8 | (uva & 0x1FF) << 16)
            t.put(blk3 + 41 * 4, uvb & 0x1FF)
        if wb:                      # ak_isp_updata_wb_gain()
            t.put(lay.blk5 + 22 * 4, wb[0] | wb[1] << 16)
            t.put(lay.blk5 + 23 * 4, wb[2])
        if weights:                 # ak_isp_vp_set_zone_weight()
            blk2 = 272 if lay.ev300 else 236
            for j in range(16):
                t.put(blk2 + (3 + j) * 4,
                      sum(weights[i][j] << (4 * i) for i in range(8)))
        if lut:
            off = (272 if lay.ev300 else 236) + 208 + 512
            for i, w in enumerate(gamma_words(lut)):
                t.put(off + 4 * i, w)
        t.load(q)
        q.write(STATS, b'\xaa' * (2 * STAT_GAP))
        f37_window(q, W, H)
        f37_exposure(q, lines, vts, gain_reg)
        q.writel(ISP + DMA_TABLE, TABLE)
        q.writel(ISP + REG_UPDATE, 1)
        q.writel(ISP + INTEN, 1 << 31 | 1 << 30 | 1)
        q.writel(ISP + GEN_CTRL, UV_MODES | ISP_ENABLE)
        step(q)
        LAST_STATS[:] = struct.unpack('<%dI' % STAT_ALL,
                                      q.read(STATS, 4 * STAT_ALL))
        w1 = LAST_STATS[:STAT_WORDS]
        y = q.read(BUF[0], W) if not uv else q.read(BUF[0] + W * H, W)
        if weights2:                # new weights, loaded with REG_UPDATE mode2
            blk2 = 272 if lay.ev300 else 236
            for j in range(16):
                t.put(blk2 + (3 + j) * 4,
                      sum(weights2[i][j] << (4 * i) for i in range(8)))
            t.load(q)
            q.writel(ISP + REG_UPDATE, mode2)
        step(q)
        w2 = struct.unpack('<%dI' % STAT_WORDS,
                           q.read(STATS + STAT_GAP, 4 * STAT_WORDS))
        return (sum(w1[:256]), w1[256]), y, (sum(w2[:256]), w2[256])
    finally:
        q.close()


# ---- aspen: the AK3918AV100's ISP and its MIS4001 (the oQo ICF001) -------
VI_A = 0x21200000
MIPI_A = 0x20400000
I2C0_A = 0x20150000
AW, AH = 640, 360               # the MIS4001's window here, and the main size
A_STATS = DDR + 0x00400000      # slot 0's statistics; slot 1's 0x4000 after
A_RGB, A_Y, A_3DNR, A_AF, A_AWB = 258, 516, 774, 1158, 1166
A_WORDS = A_AWB + 40


def i2c3(q, addr, data):
    """One write on the EV300L / AV100 controller (ak_i2c.ko)."""
    q.writel(I2C0_A + 0x14, 0x300 | addr << 1)
    buf = data.ljust(16, b'\0')
    for i in range(4):
        q.writel(I2C0_A + 0x24 + 4 * i,
                 int.from_bytes(buf[4 * i:4 * i + 4], 'little'))
    q.writel(I2C0_A, len(data) << 15 | 1 << 21)
    q.writel(I2C0_A + 0x0C, q.readl(I2C0_A + 0x0C) & (1 << 13))


def mis_write(q, reg, v):
    i2c3(q, 0x30, reg.to_bytes(2, 'big') + bytes([v]))


def aspen_frames(qemu, light, lines, vts, gain_idx, frames=2):
    """Frames of the AV100's ISP as its vendor ak_isp.ko runs them, under
    \"light\" and that MIS4001 exposure: slot 0's statistics after the first
    frame, slot 1's after the second (continuous capture, both armed)."""
    q = QTest(qemu, 'ak3918av100,sensors=mis4001@0x30:23',
              ['-global', 'ak-isp.light=%d' % light])
    try:
        # the tuning's window (rows 0..AH-1, columns 0..AW-1), VTS,
        # exposure and gain index, then out of standby
        for reg, v in ((0x3110, 0), (0x3111, 0), (0x3112, (AH - 1) >> 8),
                       (0x3113, (AH - 1) & 0xFF), (0x3114, 0), (0x3115, 0),
                       (0x3116, (AW - 1) >> 8), (0x3117, (AW - 1) & 0xFF),
                       (0x310C, vts >> 8), (0x310D, vts & 0xFF),
                       (0x3100, lines >> 8), (0x3101, lines & 0xFF),
                       (0x3102, gain_idx), (0x3006, 0)):
            mis_write(q, reg, v)
        t = bytearray(0x1198)
        put = lambda off, v: struct.pack_into('<I', t, off, v)
        put(0x140, (AW - 1) | (AH - 1) << 16)
        put(0xE28 + 25 * 4, BUF[0])
        put(0xE28 + 26 * 4, BUF[0] + AW * AH)
        put(4 * 31, BUF[1])                             # slot 1: Y, UV
        put(4 * 34, BUF[1] + AW * AH)
        # _isp_vo_set_stat_addr(): slot 0 keeps the word's bits 31:30 and
        # takes the address in 29:0; slot 1 is block 1 word 58
        put(0xE28 + 34 * 4, 0x40000000 | (A_STATS & 0x3FFFFFFF))
        put(4 * 58, A_STATS + 0x4000)
        q.write(TABLE, bytes(t))
        q.write(A_STATS, b'\xaa' * 0x8000)
        q.writel(MIPI_A + 0x04, 1)
        q.writel(MIPI_A + 0x100, 1)
        q.writel(VI_A + 0x18, TABLE)
        q.writel(VI_A + 0x1C, 1)
        q.writel(VI_A + 0x404, 3 << 4)                  # main slots 0, 1
        q.writel(VI_A + 0x408, 1 << 29)
        q.writel(VI_A + 0x00, 1 << 13 | ISP_ENABLE)     # continuous
        out = []
        frame_ns = vts * 1000000000 // 30000            # MIS4001: 30000 rows/s
        for n in range(frames):
            step(q, frame_ns + 1000)
            out.append(struct.unpack('<%dI' % A_WORDS,
                                     q.read(A_STATS + n * 0x4000, 4 * A_WORDS)))
        return out
    finally:
        q.close()


def test_aspen_stats(a, check):
    samples = (AH // 4) * (AW // 4)
    rest = (AH // 8) * (AW // 8)
    s0, s1 = aspen_frames(a.qemu, 100, 300, 400, 0)
    check(sum(s0[:256]) == samples,
          'aspen: the raw histogram at word 0, every 4th pixel of every 4th '
          'row of the whole frame (%d counted, %d sampled)'
          % (sum(s0[:256]), samples))
    check(0 < s0[256] <= 255 * samples,
          'aspen: its sum at word 256 (mean %.1f)' % (s0[256] / samples))
    check(s0[257] == 0xaaaaaaaa,
          'aspen: word 257, the 8-byte pad, is not written')
    check(sum(s0[A_RGB:A_RGB + 256]) == rest and s0[A_RGB + 256] > 0,
          'aspen: the RGB histogram at word 258, its sum at 514')
    check(sum(s0[A_Y:A_Y + 256]) == rest and s0[A_Y + 256] > 16 * rest,
          "aspen: the picture's Y histogram at word 516, its sum at 772")
    check(s0[A_3DNR] == 0xaaaaaaaa and s0[A_AF] == 0xaaaaaaaa,
          'aspen: the 3D-NR (774) and AF (1158) blocks are not written')
    zone = s0[A_AWB:A_AWB + 4]
    check(zone[3] > 0 and all(s0[A_AWB + 4 * z:A_AWB + 4 * z + 4] == zone
                              for z in range(10)),
          'aspen: ten AWB zones of R, G, B, count at word 1166 (count %d)'
          % zone[3])
    check(sum(s1[:256]) == samples and abs(s1[256] / s0[256] - 1) < 0.05,
          "aspen: slot 1's at block 1 word 58 (mean %.1f)"
          % (s1[256] / samples))
    q25, _ = aspen_frames(a.qemu, 25, 300, 400, 0)
    check(abs(q25[256] / s0[256] - 0.25) < 0.01,
          'aspen: light 25, a quarter of the mean AE meters (%.3f)'
          % (q25[256] / s0[256]))
    half, _ = aspen_frames(a.qemu, 100, 150, 400, 0)
    check(abs(half[256] / s0[256] - 0.5) < 0.01,
          'aspen: half the rows, half the level (%.3f)' % (half[256] / s0[256]))
    # gain index 32: 2x (the MIS4001 driver's table, imagedesign-mis.c)
    gained, _ = aspen_frames(a.qemu, 100, 150, 400, 32)
    check(abs(gained[256] / s0[256] - 1) < 0.01,
          'aspen: half the rows at 2x, the whole level again (%.3f)'
          % (gained[256] / s0[256]))
    dark, _ = aspen_frames(a.qemu, 1, 400, 400, 0)
    check(dark[256] / samples < 3,
          'aspen: light 1, a scene AE has to find gain for (mean %.2f)'
          % (dark[256] / samples))


def step(q, ns=FRAME_NS + 1000):
    q.cmd('clock_step %d' % ns)


def expect_bars(w):
    """The top row of the pattern, at the bar each column falls in."""
    return bytes(BARS[x * 8 // w][0] for x in range(w))


def play_y4m(path, w, h):
    """A one-frame Y4M whose every pixel says where it is: Y from the row
    and column, U and V from the chroma row and column."""
    y = bytes((x * 7 + r * 13) & 0xFF for r in range(h) for x in range(w))
    u = bytes((x * 11 + r * 5 + 40) & 0xFF for r in range(h // 2)
              for x in range(w // 2))
    v = bytes((x * 3 + r * 17 + 90) & 0xFF for r in range(h // 2)
              for x in range(w // 2))
    with open(path, 'wb') as f:
        f.write(b'YUV4MPEG2 W%d H%d F25:1 Ip A1:1 C420jpeg\n' % (w, h))
        f.write(b'FRAME\n' + y + u + v)
    return y, u, v


def test_play(a, check):
    """A recording played in place of the pattern, half the sensor's size
    each way: every sensor pixel is the recording's pixel it stretches,
    rows that are the same row of the recording included (computed once
    and written again since the 1080p scroll left the guest no time)."""
    import tempfile
    PW, PH = W // 2, H // 2
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, 'play.y4m')
        py_, pu, pv = play_y4m(path, PW, PH)
        lay = Layout(True)
        q = QTest(a.qemu, 'ak3918ev300', ['-global', 'ak-isp.source=' + path])
        try:
            t = Table(lay)
            t.crop(0, 0, W, H)
            t.size(False, W, H)
            t.frame_ctrl(0x0000FF)
            t.buffer(0, BUF[0], BUF[0] + W * H * 3 // 2)
            t.load(q)
            f37_window(q, W, H)
            q.writel(ISP + DMA_TABLE, TABLE)
            q.writel(ISP + REG_UPDATE, 1)
            q.writel(ISP + INTEN, 1 << 31 | 1)
            q.writel(ISP + GEN_CTRL, UV_MODES | ISP_ENABLE)
            step(q)
            got = q.read(BUF[0], W * H)
            uv = q.read(BUF[0] + W * H, W * H // 2)
        finally:
            q.close()
    want = bytes(py_[(r * PH // H) * PW + x * PW // W]
                 for r in range(H) for x in range(W))
    # the picture is lit after the pattern: one luma out for each luma in
    lit = {}
    same = all(lit.setdefault(w_, g) == g for w_, g in zip(want, got))
    check(same and len(set(lit.values())) > 64,
          'play: main Y is the recording stretched 2x, pixel for pixel '
          '(%d lumas)' % len(lit))
    check(all(got[(2 * k) * W:(2 * k + 1) * W] ==
              got[(2 * k + 1) * W:(2 * k + 2) * W] for k in range(H // 2)),
          'play: rows that are one row of the recording come out the same')
    cw = W // 2
    wu = bytes(pu[(r * 2 * PH // H // 2) * (PW // 2) + (2 * x * PW // W) // 2]
               for r in range(H // 2) for x in range(cw))
    wv = bytes(pv[(r * 2 * PH // H // 2) * (PW // 2) + (2 * x * PW // W) // 2]
               for r in range(H // 2) for x in range(cw))
    gu, gv = uv[0::2], uv[1::2]
    cu, cv = {}, {}
    okc = all(cu.setdefault(w_, g) == g for w_, g in zip(wu, gu)) and \
        all(cv.setdefault(w_, g) == g for w_, g in zip(wv, gv))
    check(okc and len(cu) > 32 and len(cv) > 32,
          'play: NV12 chroma is the recording\'s, U and V in place')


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

    lay = Layout(True)
    q = QTest(a.qemu, 'ak3918ev300')
    try:
        # ---- the sensor, and its reset on GPIO 79 ---------------------
        check(sensor_read(q, 0x0A) == 0x0F and sensor_read(q, 0x0B) == 0x37,
              'F37 answers 0x0F37 at 0x40 (GPIO 79 at its pull-up)')
        gpio79(q, 0)
        check(sensor_read(q, 0x0A) == 0xFF and sensor_read(q, 0x0B) == 0xFF,
              'GPIO 79 low holds it in reset: the ID reads 0xFF / 0xFF')
        gpio79(q, 1)
        check(sensor_read(q, 0x0A) == 0x0F and sensor_read(q, 0x0B) == 0x37,
              'GPIO 79 high releases it')

        # ---- capture before the sensor is set up -----------------------
        t = Table(lay)
        t.crop(0, 0, W, H)
        t.size(False, W, H)
        t.size(True, SW, SH)
        t.frame_ctrl(0x00FFFF)
        for n in range(2):
            t.buffer(n, BUF[n], BUF[n] + W * H * 3 // 2)
        t.load(q)
        for n in range(2):
            q.write(BUF[n], b'\xaa' * (W * H * 3 // 2 + SW * SH * 3 // 2 +
                                       16))
        q.writel(ISP + DMA_TABLE, TABLE)
        q.writel(ISP + REG_UPDATE, 1)
        check(q.readl(ISP + REG_UPDATE) == 0, 'REG_UPDATE load bit clears')
        # _isp_enable_buffer() for buffers 1, 2; FRAME_ALL_DONE enabled
        q.writel(ISP + INTEN, 1 << 31 | 1 << 30 | 1 << 27 | 1 << 26 | 1)
        q.writel(ISP + GEN_CTRL, UV_MODES | ISP_ENABLE)
        step(q)
        check(q.readl(ISP + STATUS) & 1 == 0,
              'sensor window not set: no frame, no FRAME_ALL_DONE')

        f37_window(q, W, H)
        step(q)
        st = q.readl(ISP + STATUS)
        check(st & 7 == 7, 'frame 0: FRAME_ALL_DONE, MAIN_DONE, SUB_DONE '
              '(STATUS 0x%x)' % st)
        check((st >> 22) & 3 == 1 and (st >> 20) & 3 == 1,
              'STATUS names buffer 2 (index 1) as next')
        y = q.read(BUF[0], W)
        check(y == expect_bars(W), 'main Y row 0: the eight bars')
        uv = q.read(BUF[0] + W * H, W)
        want = b''.join(bytes(BARS[(2 * x) * 8 // W][1:])
                        for x in range(W // 2))
        check(uv == want, 'main chroma: NV12, U V interleaved at Y + w * h')
        tail = q.read(BUF[0] + W * H * 3 // 2 - 4, 4)
        check(tail != b'\xaa' * 4, 'the NV12 plane fills w * h / 2 bytes')
        sy = q.read(BUF[0] + W * H * 3 // 2, SW)
        check(sy == expect_bars(SW), 'sub Y at main + w * h * 3 / 2, '
              '%dx%d' % (SW, SH))
        su = q.read(BUF[0] + W * H * 3 // 2 + SW * SH, SW)
        want = b''.join(bytes(BARS[(2 * x) * 8 // SW][1:])
                        for x in range(SW // 2))
        check(su == want, 'sub chroma NV12 too')
        after = q.read(BUF[0] + W * H * 3 // 2 + SW * SH * 3 // 2, 16)
        check(after == b'\xaa' * 16, 'nothing written past the sub picture')

        q.writel(ISP + STATUS, st | 0xffff)     # ispdrv_vo_clear_irq_status
        st2 = q.readl(ISP + STATUS)
        check(st2 & 0xffff == 0 and st2 >> 20 == st >> 20,
              'STATUS: done bits clear, buffer ids stay')

        step(q)
        st = q.readl(ISP + STATUS)
        check(st & 1 and (st >> 22) & 3 == 0, 'frame 1 into buffer 2, '
              'next is buffer 1 again')
        check(q.read(BUF[1], W) == expect_bars(W), 'buffer 2 written')
        # the counter strip: frame 1 sets the last cell
        last = q.read(BUF[1] + (H - 1) * W, W)
        check(last[-1] == 235 and last[0] == 16, 'frame counter cells: 1')

        # ---- disabling a buffer as irq_handle_continous_mode() does ----
        q.writel(ISP + INTEN, q.readl(ISP + INTEN) & ~(1 << 31 | 1 << 27))
        q.writel(ISP + STATUS, 0xffff)
        q.write(BUF[0], b'\x55' * 16)
        step(q)
        check(q.read(BUF[0], 16) == b'\x55' * 16,
              'buffer 1 disabled: skipped')
        check((q.readl(ISP + STATUS) >> 22) & 3 == 1, 'only buffer 2 left')
        q.writel(ISP + INTEN, q.readl(ISP + INTEN) | 1 << 31 | 1 << 27)

        # ---- the crop the release kernel never sets --------------------
        q.writel(ISP + GEN_CTRL, UV_MODES)
        q.writel(ISP + STATUS, 0xffff)
        t.crop(0, 0, 0, 0)
        t.load(q)
        q.writel(ISP + REG_UPDATE, 1)
        q.write(BUF[0], b'\xaa' * W)
        q.writel(ISP + GEN_CTRL, UV_MODES | ISP_ENABLE)
        step(q)
        check(q.readl(ISP + STATUS) & 1 == 1,
              'empty crop window: the frame still completes')
        check(q.read(BUF[0], W) == b'\xaa' * W,
              'empty crop window: nothing written')

        # ---- the table is fetched at REG_UPDATE -------------------------
        q.writel(ISP + GEN_CTRL, UV_MODES)
        q.writel(ISP + STATUS, 0xffff)
        t.crop(W // 2, 0, W // 2, H)            # the right half, scaled up
        t.load(q)
        q.writel(ISP + GEN_CTRL, UV_MODES | ISP_ENABLE)
        step(q)
        check(q.read(BUF[0], W) == b'\xaa' * W,
              'table changed but not loaded: still the empty crop')
        q.writel(ISP + REG_UPDATE, 4)               # MODE_LEAST, from the irq
        step(q)
        step(q)
        y = q.read(BUF[0], W)
        want = bytes(BARS[(W // 2 + x * (W // 2) // W) * 8 // W][0]
                     for x in range(W))
        check(y == want, 'crop of the right half, scaled to the full width')

        # ---- I420 with UV_MODE clear ------------------------------------
        q.writel(ISP + GEN_CTRL, 0)
        t.crop(0, 0, W, H)
        t.load(q)
        q.writel(ISP + REG_UPDATE, 1)
        q.writel(ISP + STATUS, 0xffff)
        q.writel(ISP + GEN_CTRL, ISP_ENABLE)
        step(q)
        step(q)
        u = q.read(BUF[0] + W * H, W // 2)
        v = q.read(BUF[0] + W * H * 5 // 4, W // 2)
        check(u == bytes(BARS[x * 16 // W][1] for x in range(W // 2)) and
              v == bytes(BARS[x * 16 // W][2] for x in range(W // 2)),
              'UV_MODE clear: I420 planes at the U and V addresses')

        # ---- sensor reset mid-stream -------------------------------------
        q.writel(ISP + STATUS, 0xffff)
        gpio79(q, 0)
        gpio79(q, 1)
        step(q)
        check(q.readl(ISP + STATUS) & 1 == 0,
              'sensor reset (window back to 0): frames stop')
    finally:
        q.close()

    # ---- EV200: enables in GEN_CTRL, its own table, I420 ---------------
    lay = Layout(False)
    # no IR-cut filter: a closed one tints greys a shade green (ak-isp.c),
    # and this compares the pattern byte for byte
    q = QTest(a.qemu, 'ak3918ev200,sensor=none,ircut-gpios=none')
    try:
        t = Table(lay)
        t.crop(0, 0, W, H)
        t.size(False, W, H)
        t.size(True, SW, SH)
        t.frame_ctrl(0x00FFFF)
        t.buffer(0, BUF[0], BUF[0] + W * H * 3 // 2)
        t.load(q)
        q.writel(ISP + 0x04, W | H << 14)           # CSI_ERR_CHECK_1
        q.writel(ISP + DMA_TABLE, TABLE)
        q.writel(ISP + REG_UPDATE, 1)
        q.writel(ISP + INTEN, 1)
        q.writel(ISP + GEN_CTRL, 1 << 15 | 1 << 21 | ISP_ENABLE)
        step(q, 1000000000 // 15 + 1000)
        st = q.readl(ISP + STATUS)
        check(st & 7 == 7 and (st >> 22) & 3 == 0,
              'EV200: frame into buffer 1, the only one (STATUS 0x%x)' % st)
        check(q.read(BUF[0], W) == expect_bars(W), 'EV200: main Y')
        u = q.read(BUF[0] + W * H, W // 2)
        check(u == bytes(BARS[x * 16 // W][1] for x in range(W // 2)),
              'EV200: I420 U plane')
        check(q.read(BUF[0] + W * H * 3 // 2, SW) == expect_bars(SW),
              'EV200: sub Y')

        # the codec's clock dividers (sysctrl 0x0C): bit 29 is the DAC
        # divider's "valid" and reads back 0; bits 11:4 are the divider, so
        # bit 9 is data (16 kHz at 400 MHz, OSR 256: divider 0x60)
        q.writel(0x08000000 + 0x0C, 1 << 29 | 0x60 << 4)
        got = q.readl(0x08000000 + 0x0C)
        check(got == 0x60 << 4,
              'EV200: DAC divider 0x60 kept, its valid bit cleared (0x%x)' % got)

        # ---- the OSD (OpenIPC/majestic#495) -----------------------------
        # A 16x4 region at (8, 6) on the main output: columns alternate
        # index 1 (Y 200) and index 0 (transparent), pixel 2n in the low
        # nibble, so byte 0x01 is "1, then 0".
        osd_bm = DDR + 0x00380000
        q.write(osd_bm, bytes([0x01] * 8 * 4))
        ctab = [0] * 12                      # V words, U words, Y words
        for i, (y_, u_, v_) in ((1, (200, 90, 160)), (2, (40, 128, 128))):
            g = 3 * (i // 4)
            ctab[g] |= v_ << 8 * (i % 4)
            ctab[g + 1] |= u_ << 8 * (i % 4)
            ctab[g + 2] |= y_ << 8 * (i % 4)
        for k, wv in enumerate(ctab):
            t.put(lay.blk4 + 4 * (11 + k), wv)

        def osd(enable, alpha=0):
            t.put(lay.blk4 + 4 * 24, osd_bm)
            t.put(lay.blk4 + 4 * 25, 8 | 6 << 13)
            t.put(lay.blk4 + 4 * 26, 23 | 9 << 13 | alpha << 28)
            t.put(lay.blk5 + 4 * 32, (1 << 22) if enable else 0)
            t.load(q)
            q.writel(ISP + REG_UPDATE, 1)
            q.writel(ISP + STATUS, 0xffff)
            step(q, 1000000000 // 15 + 1000)

        bars = expect_bars(W)
        osd(False)
        check(q.read(BUF[0] + 6 * W, W) == bars,
              'EV200 OSD: enable clear, nothing drawn')
        osd(True)
        row = q.read(BUF[0] + 6 * W, W)
        want = bytearray(bars)
        for x in range(8, 24, 2):
            want[x] = 200
        check(row == bytes(want), 'EV200 OSD: index 1 at even pixels, '
              'index 0 transparent (low nibble first)')
        check(q.read(BUF[0] + 5 * W, W) == bars and
              q.read(BUF[0] + 10 * W, W) == bars,
              'EV200 OSD: nothing above or below the region')
        u = q.read(BUF[0] + W * H + 3 * (W // 2), W // 2)
        check(u[4:12] == bytes([90] * 8),
              'EV200 OSD: chroma from each 2x2 block\'s top-left pixel')
        osd(True, alpha=8)
        row = q.read(BUF[0] + 6 * W, W)
        check(row[8] == (200 * 8 + bars[8] * 8) // 16,
              'EV200 OSD: transparency 8 is half the colour (%d)' % row[8])
        check(q.read(BUF[0] + W * H * 3 // 2 + 6 * SW, SW) == expect_bars(SW),
              'EV200 OSD: the main region leaves the sub picture alone')

        # A region at an odd x, 9..24, every pixel index 1: the chroma
        # blocks whose top-left pixel is inside are 5..12 (pixels 10..24);
        # block 4 (pixel 8) is outside it. I420, then NV12.
        q.write(osd_bm, bytes([0x11] * 8 * 4))
        t.put(lay.blk4 + 4 * 25, 9 | 6 << 13)
        t.put(lay.blk4 + 4 * 26, 24 | 9 << 13)
        t.put(lay.blk5 + 4 * 32, 1 << 22)
        t.load(q)
        q.writel(ISP + REG_UPDATE, 1)
        q.writel(ISP + STATUS, 0xffff)
        step(q, 1000000000 // 15 + 1000)
        u = q.read(BUF[0] + W * H + 3 * (W // 2), W // 2)
        bar_u = [BARS[x * 16 // W][1] for x in range(W // 2)]
        check(u[5:13] == bytes([90] * 8) and u[4] == bar_u[4] and
              u[13] == bar_u[13],
              'EV200 OSD at an odd x: I420 chroma blocks 5..12, not 4 or 13')
        q.writel(ISP + GEN_CTRL, 1 << 15 | 1 << 21 | 1 << 10 | ISP_ENABLE)
        q.writel(ISP + STATUS, 0xffff)
        step(q, 1000000000 // 15 + 1000)
        uv = q.read(BUF[0] + W * H + 3 * W, W)
        inside = all(uv[2 * c] == 90 and uv[2 * c + 1] == 160
                     for c in range(5, 13))
        outside = (uv[8] != 90 or uv[9] != 160) and \
                  (uv[26] != 90 or uv[27] != 160)
        check(inside and outside,
              'EV200 OSD at an odd x: NV12 chroma blocks 5..12, not 4 or 13')
        q.writel(ISP + GEN_CTRL, 1 << 15 | 1 << 21 | ISP_ENABLE)

        t.put(lay.blk5 + 4 * 32, 0)

        # the sub channel's 640-pixel scaler (OpenIPC/majestic#424)
        for sw, sh, frames in ((640, 360, True), (800, 448, False)):
            q.writel(ISP + GEN_CTRL, 1 << 15 | 1 << 21)     # stopped
            t.size(True, sw, sh)
            t.load(q)
            q.writel(ISP + REG_UPDATE, 1)
            q.writel(ISP + STATUS, 0xffff)
            q.writel(ISP + GEN_CTRL, 1 << 15 | 1 << 21 | ISP_ENABLE)
            step(q, 1000000000 // 15 + 1000)
            got = q.readl(ISP + STATUS) & 1
            check(bool(got) == frames, 'EV200: a %dx%d sub channel %s' % (
                sw, sh, 'completes frames' if frames
                else 'is wider than the scaler: no frames'))
    finally:
        q.close()

    # ---- the light: AE statistics and the picture -----------------------
    samples = (H // 4) * (W // 4)
    full, y_full, full2 = lit_frame(a.qemu, 100, 1125, 1125, 0x00)
    check(full[0] == samples,
          'statistics: a histogram of every 4th pixel of every 4th row '
          '(%d counted, %d sampled)' % (full[0], samples))
    check(0 < full[1] <= 255 * samples,
          'statistics: word 256 is the sum of the levels (mean %.1f)'
          % (full[1] / samples))
    # the second frame's block has moved and its counter has ticked
    check(full2[0] == samples and abs(full2[1] / full[1] - 1) < 0.05,
          "statistics: buffer 2's at block 1 word 58 (mean %.1f)"
          % (full2[1] / samples))
    check(y_full == expect_bars(W),
          'light 100, a whole frame of rows at 1x: the bars as they are')
    quarter, y_quarter, _ = lit_frame(a.qemu, 25, 1125, 1125, 0x00)
    check(abs(quarter[1] / full[1] - 0.25) < 0.01,
          'light 25: the mean AE meters is a quarter (%.3f)'
          % (quarter[1] / full[1]))
    check(y_quarter == bytes(lit_luma(c, 0.25) for c in y_full),
          'light 25: the picture is lit a quarter as brightly')
    half, _, _ = lit_frame(a.qemu, 100, 562, 1125, 0x00)
    check(abs(half[1] / full[1] - 0.5) < 0.01,
          'half the rows: half the level (%.3f)' % (half[1] / full[1]))
    gained, y_gained, _ = lit_frame(a.qemu, 100, 562, 1125, 0x10)
    check(abs(gained[1] / full[1] - 562 / 562.5) < 0.01,
          'half the rows at 2x gain: the level of a whole frame (%.3f)'
          % (gained[1] / full[1]))
    dark, y_dark, _ = lit_frame(a.qemu, 1, 1125, 1125, 0x00)
    check(dark[1] / samples < 3 and max(y_dark) < 60,
          'light 1 at 1x: a dark picture AE has to find gain for '
          '(mean %.2f, brightest luma %d)' % (dark[1] / samples, max(y_dark)))

    # ---- the table's RGB gamma shapes the picture ------------------------
    linear = [round(i * 1023 / 128) for i in range(129)]
    _, y_lin, _ = lit_frame(a.qemu, 100, 1125, 1125, 0x00, linear)
    check(y_lin == bytes(gamma_luma(c, 1.0, linear) for c in y_full),
          'a straight-line RGB gamma: the picture is the linear level')
    hlg = hlg_lut()
    _, y_hlg, _ = lit_frame(a.qemu, 100, 1125, 1125, 0x00, hlg)
    check(y_hlg == bytes(gamma_luma(c, 1.0, hlg) for c in y_full),
          "majestic's HLG curve in the table: the picture follows it")
    check(y_hlg != y_full, 'and it is not the SDR picture')

    # ---- the YUV effect: a night style's grey ---------------------------
    _, uv_none, _ = lit_frame(a.qemu, 100, 1125, 1125, 0x00, uv=True)
    _, uv_day, _ = lit_frame(a.qemu, 100, 1125, 1125, 0x00, effect=(64, 0, 64, 0), uv=True)
    _, uv_night, _ = lit_frame(a.qemu, 100, 1125, 1125, 0x00, effect=(70, 0, 0, 0), uv=True)
    check(uv_day == uv_none and len(set(uv_none)) > 1,
          'the day effect (64, 0, 64, 0): the colours as they are')
    check(set(uv_night) == {128},
          'the night effect (uv_a 0): no chroma, a grey picture')

    # ---- the YUV effect's chroma is a rotation (OpenIPC/majestic#442) ----
    def turned(row, uva, uvb):
        out = bytearray(row)
        for i in range(0, len(row), 2):
            cb, cr = row[i] - 128, row[i + 1] - 128
            out[i] = max(0, min(255, 128 + int((uva * cb + uvb * cr) / 64)))
            out[i + 1] = max(0, min(255, 128 + int((uva * cr - uvb * cb) / 64)))
        return bytes(out)
    _, uv_hue, _ = lit_frame(a.qemu, 100, 1125, 1125, 0x00,
                             effect=(64, 0, 32, 55), uv=True)
    check(uv_hue == turned(uv_none, 32, 55) and uv_hue != uv_none,
          'hue: (uv_a, uv_b) = (32, 55) turns the chroma 60 degrees, '
          'Cb\' = (uv_a Cb + uv_b Cr) / 64, Cr\' = (uv_a Cr - uv_b Cb) / 64')
    _, uv_sat, _ = lit_frame(a.qemu, 100, 1125, 1125, 0x00,
                             effect=(64, 0, 128, 0), uv=True)
    check(uv_sat == turned(uv_none, 128, 0),
          'saturation: uv_a 128 doubles the chroma, uv_b 0 keeps the hue')
    _, y_con, _ = lit_frame(a.qemu, 100, 1125, 1125, 0x00,
                            effect=(32, 40, 64, 0))
    check(y_con == bytes(min(255, c * 32 // 64 + 40) for c in y_full),
          'luma: Y x y_a / 64 + y_b')

    # ---- white balance gains (OpenIPC/majestic#443) ---------------------
    _, uv_unity, _ = lit_frame(a.qemu, 100, 1125, 1125, 0x00, uv=True,
                               wb=(413, 256, 310))
    check(uv_unity == uv_none,
          'WB at the sensor\'s balance (wb-r 413, wb-b 310): the colours as they are')
    _, uv_flat, _ = lit_frame(a.qemu, 100, 1125, 1125, 0x00, uv=True,
                              wb=(256, 256, 256))
    check(uv_flat[1] < 120,
          'WB 1x each: a daylight sensor\'s grey loses its red (Cb %d, Cr %d)'
          % (uv_flat[0], uv_flat[1]))
    _, uv_red, _ = lit_frame(a.qemu, 100, 1125, 1125, 0x00, uv=True,
                             wb=(600, 256, 256))
    # the first bar is white (180, 128, 128): a red gain pushes Cr up
    check(uv_red[1] > 140 and uv_red[0] < 128,
          'WB R 600: the white bar turns red (Cb %d, Cr %d)'
          % (uv_red[0], uv_red[1]))
    _, uv_blue, _ = lit_frame(a.qemu, 100, 1125, 1125, 0x00, uv=True,
                              wb=(256, 256, 600))
    check(uv_blue[0] > 150 and uv_blue[1] < 128,
          'WB B 600: the white bar turns blue (Cb %d, Cr %d)'
          % (uv_blue[0], uv_blue[1]))

    # ---- statistics: Y histogram, AWB, AE zone weights -------------------
    lit_frame(a.qemu, 100, 1125, 1125, 0x00, effect=(64, 0, 64, 0))
    yh = LAST_STATS[514:771]
    mean0 = yh[256] / max(1, sum(yh[:256]))
    coarse = ((H + 7) // 8) * ((W // 4 + 1) // 2)
    check(sum(yh[:256]) == coarse and 16 <= mean0 <= 235,
          'Y histogram at word 514: every 8th pixel and row, sum at 770 '
          '(mean %.1f)' % mean0)
    lit_frame(a.qemu, 100, 1125, 1125, 0x00, effect=(64, 30, 64, 0))
    yh = LAST_STATS[514:771]
    mean1 = yh[256] / max(1, sum(yh[:256]))
    check(25 < mean1 - mean0 <= 30,
          'and it is the picture: y_b +30 moves its mean %.1f' % (mean1 - mean0))
    rgbh = LAST_STATS[257:514]
    check(sum(rgbh[:256]) == coarse, 'RGB histogram at word 257')
    awb = LAST_STATS[771 + 256 + 5:]
    zones = [awb[4 * z:4 * z + 4] for z in range(10)]
    r, g, b, n = zones[0]
    check(n > 0 and all(z == zones[0] for z in zones) and
          abs(r / g - 256 / 413) < 0.02 and abs(b / g - 256 / 310) < 0.02,
          'AWB: the grey samples in every zone, raw R / G = 256 / 413 and B / G '
          '= 256 / 310, the sensor\'s response (%d samples)' % n)
    lit_frame(a.qemu, 100, 1125, 1125, 0x00, crop=(W // 2, 0, W // 2, H))
    raw = LAST_STATS[:257]
    check(sum(raw[:256]) == (W // 2 // 4) * (H // 4) and
          raw[256] / sum(raw[:256]) != full[1] / samples,
          'statistics on the crop window: half the frame, half the samples, '
          'and its own mean (%.1f against %.1f)'
          % (raw[256] / max(sum(raw[:256]), 1), full[1] / samples))
    left = [[15 if j < 6 else 0 for j in range(16)] for i in range(8)]
    lit_frame(a.qemu, 100, 1125, 1125, 0x00, weights=left)
    raw = LAST_STATS[:257]
    cols = sum(1 for i in range(W // 4) if i * 4 * 16 // W < 6)
    check(sum(raw[:256]) == 15 * cols * (H // 4),
          'AE zone weights: a sample counts its zone\'s weight times, 0 not '
          'at all (%d)' % sum(raw[:256]))
    check(raw[256] / sum(raw[:256]) != full[1] / samples,
          'and the metered mean moves (%.1f against %.1f)'
          % (raw[256] / sum(raw[:256]), full[1] / samples))

    right = [[15 if j >= 10 else 0 for j in range(16)] for i in range(8)]
    _, _, least = lit_frame(a.qemu, 100, 1125, 1125, 0x00, weights=left,
                            weights2=right, mode2=4)
    _, _, alll = lit_frame(a.qemu, 100, 1125, 1125, 0x00, weights=left,
                           weights2=right, mode2=1)
    rcols = sum(1 for i in range(W // 4) if i * 4 * 16 // W >= 10)
    check(least[0] == 15 * cols * (H // 4),
          'new zone weights and a MODE_LEAST load: still metered with the '
          'old ones (OpenIPC/linux#392)')
    check(alll[0] == 15 * rcols * (H // 4),
          'a MODE_ALL load: the new ones')

    # ---- aspen (the AV100): its statistics' layout and address ---------
    test_aspen_stats(a, check)
    test_play(a, check)

    # ---- fault injection: a core that never finishes its frame ---------
    q = QTest(a.qemu, 'ak3918ev300', ['-global', 'ak-isp.stuck-busy=on'])
    try:
        check(q.readl(ISP + STATUS) & (1 << 14),
              'stuck-busy: STATUS bit 14 (ISP_UNDER_WORKING) reads set')
        q.writel(ISP + STATUS, 1 << 14)
        check(q.readl(ISP + STATUS) & (1 << 14),
              'stuck-busy: and stays set when written')
    finally:
        q.close()
    q = QTest(a.qemu, 'ak3918ev300')
    try:
        check(q.readl(ISP + STATUS) & (1 << 14) == 0,
              'without it, bit 14 reads clear')
    finally:
        q.close()

    print('%d failure(s)' % fails if fails else 'all ok')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
