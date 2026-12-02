#!/usr/bin/env python3
"""hisi-tde: the Hi3536CV100's two-dimensional engine, no guest needed.

QEMU runs the machine under qtest and this script plays the tde_v1_0 driver
(HiSTB tde_hal_k.c / tde_osilist_k.c, the generation of hi3536c_tde.ko): it
builds nodes in DRAM -- the registers an update mask selects, packed in
order, then the 12-byte tail (next node, its update mask) -- writes RST, INT
and the first node's address and mask, starts the list and lets virtual
time pass. Each operation's output is compared with the same operation done
here in Python:

  - quick fill and quick copy (raw pixels), and a copy within one surface
    the right way round for overlap (reverse scan, last pixel given);
  - a single-source blit ARGB8888 -> ARGB1555 and RGB565 -> ARGB8888,
    a 1-bit alpha expanded through COLOR_CONV's alpha0 / alpha1;
  - a 2x resize (nearest), pattern fill, a ROP (XOR);
  - two-source blend (source over), foreground colour key, inside clip;
  - a two-node list whose second node updates only some registers;
  - STA busy until the list ends, AQ_ADDR the last node, INT list / node
    done write-1-to-clear, the GIC line, RST;
  - a list bigger than one batch (4 Mpixels) stays busy across batches;
  - a surface nobody answers ends the list with the bus error (bit 31),
    which interrupts with no enable;
  - migrated with list done pending: the line is up on the other side,
    and drops when INT is cleared there.

    python3 qemu/tests/test-hisi-tde.py [--qemu PATH]
"""
import argparse
import os
import shutil
import socket
import struct
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from qtest_harness import QTest     # noqa: E402

TDE = 0x13050000
SPI = 32
GICD = 0x10301000
DRAM = 0x80000000
NODES = DRAM + 0x100000
SRC = DRAM + 0x200000
DST = DRAM + 0x400000
SRC2 = DRAM + 0x600000

RST, CTRL, AQ_ADDR, STA, INT = 0x804, 0x808, 0x810, 0x814, 0x818
AQ_NADDR, AQ_UPDATE, AQ_UPDATE2 = 0x830, 0x834, 0x85c

(R_INS, R_S1_ADDR, R_S1_TYPE, R_S1_XY, R_S1_FILL, R_S2_ADDR, R_S2_TYPE,
 R_S2_XY, R_S2_SIZE, R_S2_FILL, R_TAR_ADDR, R_TAR_TYPE, R_TAR_XY,
 R_TS_SIZE, R_COLOR_CONV) = range(15)
R_RSZ_STEP, R_RSZ_Y_OFST, R_RSZ_X_OFST = 19, 20, 21
R_ALU, R_CK_MIN, R_CK_MAX, R_CLIP_START, R_CLIP_STOP = 26, 27, 28, 29, 30
R_RSZ_VSTEP, R_ARGB_ORDER, R_CK_MASK, R_ALPHA_BLEND = 35, 36, 37, 39
NREGS = 42
FULL = (1 << NREGS) - 1

F_RGB565, F_ARGB1555, F_ARGB8888 = 2, 5, 7
S_OFF, S_BMP, S_PATTERN, S_FILL, S_QCOPY, S_QFILL = 0, 1, 2, 3, 5, 7
ALU_SRC1, ALU_ROP, ALU_BLEND, ALU_SRC2 = 0, 1, 2, 7

failures = 0


def check(cond, what):
    global failures
    print(('PASS  ' if cond else 'FAIL  ') + what)
    if not cond:
        failures += 1


def stype(pitch, fmt, hrev=False, vrev=False, alpha_exp=False):
    return (pitch | fmt << 16 | hrev << 24 | vrev << 25 | alpha_exp << 29)


def xy(x, y):
    return x | y << 16


def ins(s1, s2, resize=False, ck=False, clip=False):
    return s1 | s2 << 3 | resize << 6 | ck << 12 | clip << 14


def alu(mode, ga=0xff, rgbrop=0, ck_sel=0, ck_modes=(0, 0, 0, 2)):
    v = mode | rgbrop << 9 | ga << 13 | ck_sel << 29
    for i, m in enumerate(ck_modes):            # B, G, R, A
        v |= m << (21 + 2 * i)
    return v


def node_bytes(regs, update, nxt=0, nxt_update=0):
    words = [regs.get(r, 0) for r in range(NREGS) if update >> r & 1]
    words += [nxt, nxt_update & 0xffffffff, nxt_update >> 32]
    return struct.pack('<%dI' % len(words), *words)


# --- pixels ---------------------------------------------------------------

def to8(v, w):
    v &= (1 << w) - 1
    v <<= 8 - w
    while w < 8:
        v |= v >> w
        w *= 2
    return v & 0xff


def dec1555(v, a0=0, a1=255, exp=False):
    a = (a1 if v >> 15 else a0) if exp else (255 if v >> 15 else 0)
    return (a, to8(v >> 10, 5), to8(v >> 5, 5), to8(v, 5))


def enc1555(p):
    a, r, g, b = p
    return (a >> 7) << 15 | (r >> 3) << 10 | (g >> 3) << 5 | b >> 3


def dec565(v):
    return (255, to8(v >> 11, 5), to8(v >> 5, 6), to8(v, 5))


def dec8888(v):
    return (v >> 24, v >> 16 & 0xff, v >> 8 & 0xff, v & 0xff)


def enc8888(p):
    return p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3]


def put(qt, base, pitch, w, h, bpp, pixels, x=0, y=0):
    fmt = '<H' if bpp == 2 else '<I'
    for j in range(h):
        row = b''.join(struct.pack(fmt, pixels[j * w + i]) for i in range(w))
        qt.write(base + (y + j) * pitch + x * bpp, row)


def get(qt, base, pitch, w, h, bpp, x=0, y=0):
    fmt = '<%d%s' % (w, 'H' if bpp == 2 else 'I')
    out = []
    for j in range(h):
        out += struct.unpack(fmt, qt.read(base + (y + j) * pitch + x * bpp,
                                          w * bpp))
    return out


def run(qt, first, update, wait=True):
    qt.writel(TDE + RST, 0xffffffff)
    qt.writel(TDE + INT, 0x800f001f)
    qt.writel(TDE + AQ_NADDR, first)
    qt.writel(TDE + AQ_UPDATE, update & 0xffffffff)
    qt.writel(TDE + AQ_UPDATE2, update >> 32)
    qt.writel(TDE + CTRL, 1)
    if wait:
        qt.cmd('clock_step 1000000')


def gic_pending(qt):
    n = SPI + 32
    return bool(qt.readl(GICD + 0x200 + n // 32 * 4) >> (n % 32) & 1)


def one(qt, regs):
    qt.write(NODES, node_bytes(regs, FULL))
    run(qt, NODES, FULL)


def lcg(seed):
    while True:
        seed = (seed * 1103515245 + 12345) & 0x7fffffff
        yield seed


def test(qt):
    rnd = lcg(7)
    W, H, P = 24, 10, 128

    # control contract around one quick fill
    qt.write(DST, bytes(P * H))
    qt.write(NODES, node_bytes({
        R_INS: ins(S_QFILL, S_OFF), R_S1_FILL: 0x7c1f7c1f,
        R_TAR_ADDR: DST, R_TAR_TYPE: stype(P, F_ARGB1555),
        R_TAR_XY: xy(2, 1), R_TS_SIZE: xy(W, H - 2)}, FULL))
    qt.writel(GICD + 0x100 + (SPI + 32) // 32 * 4, 1 << ((SPI + 32) % 32))
    run(qt, NODES, FULL, wait=False)
    check(qt.readl(TDE + STA) & 1 == 1, 'busy once started')
    qt.cmd('clock_step 1000000')
    check(qt.readl(TDE + STA) & 1 == 0, 'idle when the list is done')
    i = qt.readl(TDE + INT)
    check(i & 0x30000 == 0x30000, 'INT: list and node done (0x%x)' % i)
    check(qt.readl(TDE + AQ_ADDR) == NODES, 'AQ_ADDR: the last node')
    check(gic_pending(qt), 'GIC SPI %d raised' % SPI)
    qt.writel(TDE + INT, i)
    check(qt.readl(TDE + INT) & 0xffff0000 == 0, 'INT status cleared, '
          'enables 0x%x kept' % (qt.readl(TDE + INT) & 0xffff))
    out = get(qt, DST, P, W + 4, H, 2)
    exp = [0x7c1f if 2 <= x < W + 2 and 1 <= y < H - 1 else 0
           for y in range(H) for x in range(W + 4)]
    check(out == exp, 'quick fill: the rectangle, nothing around it')

    # quick copy, then an overlapping copy with reverse scan
    src = [next(rnd) & 0xffff for _ in range(W * H)]
    put(qt, SRC, P, W, H, 2, src)
    one(qt, {R_INS: ins(S_QCOPY, S_OFF), R_S1_ADDR: SRC,
             R_S1_TYPE: stype(P, F_ARGB1555), R_S1_XY: 0,
             R_TAR_ADDR: DST, R_TAR_TYPE: stype(P, F_ARGB1555),
             R_TAR_XY: 0, R_TS_SIZE: xy(W, H)})
    check(get(qt, DST, P, W, H, 2) == src, 'quick copy')
    # move columns 0..W-5 right by 4 within DST, scanning right to left
    one(qt, {R_INS: ins(S_QCOPY, S_OFF), R_S1_ADDR: DST,
             R_S1_TYPE: stype(P, F_ARGB1555, hrev=True, vrev=True),
             R_S1_XY: xy(W - 5, H - 1),
             R_TAR_ADDR: DST,
             R_TAR_TYPE: stype(P, F_ARGB1555, hrev=True, vrev=True),
             R_TAR_XY: xy(W - 1, H - 1), R_TS_SIZE: xy(W - 4, H)})
    exp = [src[y * W + (x - 4 if x >= 4 else x)]
           for y in range(H) for x in range(W)]
    check(get(qt, DST, P, W, H, 2) == exp,
          'overlapping copy, reverse scan (last pixel given)')

    # single-source blit ARGB8888 -> ARGB1555
    s32 = [(next(rnd) | (0xff000000 if next(rnd) & 1 else 0)) & 0xffffffff
           for _ in range(W * H)]
    put(qt, SRC, P, W, H, 4, s32)
    one(qt, {R_INS: ins(S_OFF, S_BMP), R_ALU: alu(ALU_SRC2),
             R_S2_ADDR: SRC, R_S2_TYPE: stype(P, F_ARGB8888), R_S2_XY: 0,
             R_S2_SIZE: xy(W, H),
             R_TAR_ADDR: DST, R_TAR_TYPE: stype(P, F_ARGB1555),
             R_TAR_XY: 0, R_TS_SIZE: xy(W, H)})
    check(get(qt, DST, P, W, H, 2) == [enc1555(dec8888(v)) for v in s32],
          'blit ARGB8888 -> ARGB1555')

    # ARGB1555 -> ARGB1555, from inside a wider surface: straight through
    put(qt, SRC, P, W, H, 2, src)
    one(qt, {R_INS: ins(S_OFF, S_BMP), R_ALU: alu(ALU_SRC2),
             R_S2_ADDR: SRC, R_S2_TYPE: stype(P, F_ARGB1555),
             R_S2_XY: xy(3, 2), R_S2_SIZE: xy(W - 3, H - 2),
             R_TAR_ADDR: DST, R_TAR_TYPE: stype(P, F_ARGB1555),
             R_TAR_XY: 0, R_TS_SIZE: xy(W - 3, H - 2)})
    exp = [src[(y + 2) * W + x + 3]
           for y in range(H - 2) for x in range(W - 3)]
    check(get(qt, DST, P, W - 3, H - 2, 2) == exp,
          'blit ARGB1555 -> ARGB1555 (same format, offset source)')

    # RGB565 -> ARGB8888 (alpha 255), and ARGB1555 -> ARGB8888 through
    # alpha0 / alpha1
    s16 = [next(rnd) & 0xffff for _ in range(W * H)]
    put(qt, SRC, P, W, H, 2, s16)
    one(qt, {R_INS: ins(S_OFF, S_BMP), R_ALU: alu(ALU_SRC2),
             R_S2_ADDR: SRC, R_S2_TYPE: stype(P, F_RGB565),
             R_S2_SIZE: xy(W, H),
             R_TAR_ADDR: DST, R_TAR_TYPE: stype(P, F_ARGB8888),
             R_TS_SIZE: xy(W, H)})
    check(get(qt, DST, P, W, H, 4) == [enc8888(dec565(v)) for v in s16],
          'blit RGB565 -> ARGB8888')
    one(qt, {R_INS: ins(S_OFF, S_BMP), R_ALU: alu(ALU_SRC2),
             R_COLOR_CONV: 0x40 << 16 | 0xc0 << 24,
             R_S2_ADDR: SRC, R_S2_TYPE: stype(P, F_ARGB1555, alpha_exp=True),
             R_S2_SIZE: xy(W, H),
             R_TAR_ADDR: DST, R_TAR_TYPE: stype(P, F_ARGB8888),
             R_TS_SIZE: xy(W, H)})
    check(get(qt, DST, P, W, H, 4) ==
          [enc8888(dec1555(v, 0x40, 0xc0, True)) for v in s16],
          'ARGB1555 alpha bit through alpha0 / alpha1')

    # 2x resize, nearest
    sw, sh = 6, 4
    small = [next(rnd) & 0xffff for _ in range(sw * sh)]
    put(qt, SRC, P, sw, sh, 2, small)
    one(qt, {R_INS: ins(S_OFF, S_BMP, resize=True), R_ALU: alu(ALU_SRC2),
             R_S2_ADDR: SRC, R_S2_TYPE: stype(P, F_ARGB1555),
             R_S2_SIZE: xy(sw, sh), R_RSZ_STEP: 2048, R_RSZ_VSTEP: 2048,
             R_TAR_ADDR: DST, R_TAR_TYPE: stype(P, F_ARGB1555),
             R_TS_SIZE: xy(2 * sw, 2 * sh)})
    exp = [small[(y // 2) * sw + x // 2]
           for y in range(2 * sh) for x in range(2 * sw)]
    check(get(qt, DST, P, 2 * sw, 2 * sh, 2) == exp, 'resize 2x (nearest)')

    # pattern fill: the 6x4 tile repeated
    one(qt, {R_INS: ins(S_OFF, S_PATTERN), R_ALU: alu(ALU_SRC2),
             R_S2_ADDR: SRC, R_S2_TYPE: stype(P, F_ARGB1555),
             R_S2_SIZE: xy(sw, sh),
             R_TAR_ADDR: DST, R_TAR_TYPE: stype(P, F_ARGB1555),
             R_TS_SIZE: xy(W, H)})
    exp = [small[(y % sh) * sw + x % sw] for y in range(H) for x in range(W)]
    check(get(qt, DST, P, W, H, 2) == exp, 'pattern fill')

    # two sources: ROP XOR, source-over blend
    bg = [next(rnd) & 0xffffffff for _ in range(W * H)]
    fg = [next(rnd) & 0xffffffff for _ in range(W * H)]
    put(qt, SRC, P, W, H, 4, bg)
    put(qt, SRC2, P, W, H, 4, fg)
    two = {R_S1_ADDR: SRC, R_S1_TYPE: stype(P, F_ARGB8888),
           R_S2_ADDR: SRC2, R_S2_TYPE: stype(P, F_ARGB8888),
           R_S2_SIZE: xy(W, H),
           R_TAR_ADDR: DST, R_TAR_TYPE: stype(P, F_ARGB8888),
           R_TS_SIZE: xy(W, H)}
    one(qt, {**two, R_INS: ins(S_BMP, S_BMP),
             R_ALU: alu(ALU_ROP, rgbrop=6) | 6 << 5})
    check(get(qt, DST, P, W, H, 4) == [a ^ b for a, b in zip(bg, fg)],
          'ROP XOR (RGB and alpha)')

    def over(b, f):
        ba, fa = dec8888(b), dec8888(f)
        a2 = fa[0]
        o = [min(255, (x1 * (255 - a2) + x2 * 255 + 127) // 255)
             for x1, x2 in zip(ba[1:], fa[1:])]
        oa = min(255, (ba[0] * (255 - a2) + a2 * 255 + 127) // 255)
        return enc8888((oa, *o))
    # src1 INVSRC2ALPHA (5), src2 ONE (1), both pixel alphas on (the
    # driver always sets src1's, TdeHalNodeSetBlend)
    one(qt, {**two, R_INS: ins(S_BMP, S_BMP), R_ALU: alu(ALU_BLEND),
             R_ALPHA_BLEND: 5 | 1 << 6 | 1 << 8 | 1 << 14})
    check(get(qt, DST, P, W, H, 4) == [over(b, f) for b, f in zip(bg, fg)],
          'blend: source over')

    # foreground colour key: keyed foreground pixels show the background
    key = fg[3] & 0x00ffffff
    fgk = [(v & 0xff000000) | key if i % 3 == 0 else v
           for i, v in enumerate(fg)]
    put(qt, SRC2, P, W, H, 4, fgk)
    one(qt, {**two, R_INS: ins(S_BMP, S_BMP, ck=True),
             R_ALU: alu(ALU_SRC2, ck_sel=2),
             R_CK_MIN: key, R_CK_MAX: key, R_CK_MASK: 0xffffffff})
    exp = [bg[i] if i % 3 == 0 else fgk[i] for i in range(W * H)]
    check(get(qt, DST, P, W, H, 4) == exp, 'foreground colour key')

    # inside clip: only the clip rectangle is written
    qt.write(DST, bytes(P * H))
    one(qt, {R_INS: ins(S_OFF, S_FILL, clip=True), R_ALU: alu(ALU_SRC2),
             R_S2_TYPE: stype(0, F_ARGB8888), R_S2_FILL: 0x11223344,
             R_CLIP_START: xy(3, 2), R_CLIP_STOP: xy(9, 5),
             R_TAR_ADDR: DST, R_TAR_TYPE: stype(P, F_ARGB8888),
             R_TS_SIZE: xy(W, H)})
    exp = [0x11223344 if 3 <= x <= 9 and 2 <= y <= 5 else 0
           for y in range(H) for x in range(W)]
    check(get(qt, DST, P, W, H, 4) == exp, 'fill, inside clip')

    # a list of two nodes; the second updates only TAR_XY and S1_FILL
    qt.write(DST, bytes(P * H))
    n2 = NODES + 0x400
    part = 1 << R_S1_FILL | 1 << R_TAR_XY
    qt.write(NODES, node_bytes({
        R_INS: ins(S_QFILL, S_OFF), R_S1_FILL: 0x11111111,
        R_TAR_ADDR: DST, R_TAR_TYPE: stype(P, F_ARGB8888),
        R_TAR_XY: xy(0, 0), R_TS_SIZE: xy(4, 2)}, FULL, n2, part))
    qt.write(n2, node_bytes({R_S1_FILL: 0x22222222, R_TAR_XY: xy(8, 4)},
                            part))
    run(qt, NODES, FULL)
    out = get(qt, DST, P, W, H, 4)
    exp = [0x11111111 if x < 4 and y < 2 else
           0x22222222 if 8 <= x < 12 and 4 <= y < 6 else 0
           for y in range(H) for x in range(W)]
    check(out == exp, 'two-node list, partial update of the second')
    check(qt.readl(TDE + AQ_ADDR) == n2, 'AQ_ADDR: the second node')

    # rows moved down by 2 within one surface: bottom-up scan
    rows = [next(rnd) & 0xffff for _ in range(W * H)]
    put(qt, DST, P, W, H, 2, rows)
    one(qt, {R_INS: ins(S_QCOPY, S_OFF), R_S1_ADDR: DST,
             R_S1_TYPE: stype(P, F_ARGB1555, vrev=True),
             R_S1_XY: xy(0, H - 3),
             R_TAR_ADDR: DST, R_TAR_TYPE: stype(P, F_ARGB1555, vrev=True),
             R_TAR_XY: xy(0, H - 1), R_TS_SIZE: xy(W, H - 2)})
    exp = [rows[(y - 2 if y >= 2 else y) * W + x]
           for y in range(H) for x in range(W)]
    check(get(qt, DST, P, W, H, 2) == exp,
          'overlapping copy downwards, bottom-up scan')

    # three 2048 x 1024 fills, 2 Mpixels each: two batches, busy between
    BW, BH, BP = 2048, 1024, 2048 * 2
    big = DRAM + 0x1000000
    for k in range(3):
        qt.write(NODES + k * 0x400, node_bytes({
            R_INS: ins(S_QFILL, S_OFF), R_S1_FILL: 0x1111 * (k + 1),
            R_TAR_ADDR: big, R_TAR_TYPE: stype(BP, F_ARGB1555),
            R_TAR_XY: 0, R_TS_SIZE: xy(BW, BH)},
            FULL, NODES + (k + 1) * 0x400 if k < 2 else 0,
            FULL if k < 2 else 0))
    run(qt, NODES, FULL, wait=False)
    qt.cmd('clock_step 30000')
    busy = qt.readl(TDE + STA) & 1
    qt.cmd('clock_step 1000000')
    check(busy == 1 and qt.readl(TDE + STA) & 1 == 0 and
          qt.readl(TDE + AQ_ADDR) == NODES + 0x800,
          'a list over one batch: busy after the first, done after')
    check(get(qt, big + (BH - 2) * BP, BP, 4, 1, 2) == [0x3333] * 4,
          'its last node ran')

    # a target at an address nobody answers: bus error, interrupt
    qt.writel(GICD + 0x280 + (SPI + 32) // 32 * 4, 1 << ((SPI + 32) % 32))
    qt.write(NODES, node_bytes({
        R_INS: ins(S_OFF, S_FILL), R_ALU: alu(ALU_SRC2),
        R_S2_TYPE: stype(0, F_ARGB8888), R_S2_FILL: 0x12345678,
        R_TAR_ADDR: 0x3f000000, R_TAR_TYPE: stype(P, F_ARGB8888),
        R_TS_SIZE: xy(4, 2)}, FULL))
    run(qt, NODES, FULL)
    i = qt.readl(TDE + INT)
    check(i & 0x80000000 and qt.readl(TDE + STA) & 1 == 0,
          'unanswered surface: bus error (INT 0x%08x), idle' % i)
    check(gic_pending(qt), 'the bus error interrupts')
    qt.writel(TDE + INT, i)

    # RST stops a list that has not run yet
    qt.write(DST, bytes(16))
    qt.write(NODES, node_bytes({
        R_INS: ins(S_QFILL, S_OFF), R_S1_FILL: 0x33333333,
        R_TAR_ADDR: DST, R_TAR_TYPE: stype(P, F_ARGB8888),
        R_TS_SIZE: xy(4, 1)}, FULL))
    run(qt, NODES, FULL, wait=False)
    qt.writel(TDE + RST, 0xffffffff)
    qt.cmd('clock_step 1000000')
    check(qt.readl(TDE + STA) & 1 == 0 and get(qt, DST, P, 4, 1, 4) == [0] * 4,
          'RST: idle, the list not run')


def test_migration(args):
    tmp = tempfile.mkdtemp()
    mon, mig = os.path.join(tmp, 'mon'), os.path.join(tmp, 'state.mig')

    def hmp(line, until, poll):
        c = socket.socket(socket.AF_UNIX)
        c.connect(mon)
        c.settimeout(0.2)
        c.sendall(line.encode() + b'\n')
        buf, end = b'', time.time() + 30
        while time.time() < end and not until(buf):
            try:
                buf += c.recv(4096)
            except socket.timeout:
                c.sendall(poll + b'\n')
        c.close()
        return buf
    try:
        qt = QTest(args.qemu, 'hi3536cv100',
                   ['-m', '256M', '-monitor',
                    'unix:%s,server=on,wait=off' % mon])
        qt.write(NODES, node_bytes({
            R_INS: ins(S_QFILL, S_OFF), R_S1_FILL: 0x5555,
            R_TAR_ADDR: DST, R_TAR_TYPE: stype(128, F_ARGB1555),
            R_TS_SIZE: xy(4, 1)}, FULL))
        qt.writel(GICD + 0x100 + (SPI + 32) // 32 * 4, 1 << ((SPI + 32) % 32))
        run(qt, NODES, FULL)
        out = hmp('migrate file:' + mig, lambda b: b'completed' in b,
                  b'info migrate')
        qt.close()
        check(b'completed' in out, 'migration: state saved with done pending')
        os.unlink(mon)
        qt = QTest(args.qemu, 'hi3536cv100',
                   ['-m', '256M', '-incoming', 'file:' + mig, '-monitor',
                    'unix:%s,server=on,wait=off' % mon])
        hmp('info status', lambda b: b'VM status: paused' in b and
            b'inmigrate' not in b.split(b'VM status')[-1], b'info status')
        i = qt.readl(TDE + INT)
        check(i & 0x30000 == 0x30000 and gic_pending(qt),
              'migration: INT 0x%x and the line restored' % i)
        qt.writel(TDE + INT, i)
        qt.writel(GICD + 0x280 + (SPI + 32) // 32 * 4, 1 << ((SPI + 32) % 32))
        check(not gic_pending(qt), 'migration: cleared, the line drops')
        qt.close()
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default=os.path.join(
        here, '../../qemu-src/build/qemu-system-arm'))
    args = ap.parse_args()
    qt = QTest(args.qemu, 'hi3536cv100', ['-m', '256M'])
    try:
        test(qt)
    finally:
        qt.close()
    test_migration(args)
    print('%d failure(s)' % failures)
    sys.exit(1 if failures else 0)


if __name__ == '__main__':
    main()
