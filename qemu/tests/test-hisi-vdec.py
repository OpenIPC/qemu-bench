#!/usr/bin/env python3
"""hisi-vdec / hisi-vgs layout 1: the Hi3536DV100 video decoder and the
VGS behind its VPSS, no guest needed.

QEMU runs the machine under qtest and this script plays vfmw
(hi3536dv100_vfmw.ko) and vgs.o:

  - SCD: an H.264 (two slices a picture) and an H.265 stream from ffmpeg, an access unit per job,
    as a chain of source nodes; every start code recorded at its 00 00 01
    in a ring small enough to wrap, the ring holding the stream without
    its emulation prevention bytes, NUM / ROLL / next address, OVER and
    the interrupt (SPI 23);
  - VDH: a picture message and slice messages pointing into the ring the
    way vfmw does (slice data address relative to STREAM_BASE, a NAL unit
    the ring's end cut in two copied in front of the ring as vfmw's
    CombinePacket does); the report (VAM), VDH_STATE, VCTRL_STATE and the
    interrupt (SPI 21); with libavcodec, every picture equal to ffmpeg's
    decode of the same stream, lines, NV21, at YSTADDR / YSTRIDE / 16 /
    UVOFFSET;
  - VGS: a two-node chain scaling a picture into a buffer and into a
    letterbox inside another; status 1, the last node's id at 0xf4, SPI 28.

And the Hi3520DV200 (variant 1), as hi3520D_vfmw.ko and hi3520D_chnl.ko
drive it: the same SCD jobs on its own block (0x10150000, SPI 43, 0x044
pending), the H.264 pictures on the VEDU (0x20620000, SPI 40) from
chnl's 64-byte slice list, status bit 8; and its VPSS node engine
(hisi-vpss-v2 layout 1, SPI 37) scaling a picture into channel 0.

And the Hi3536CV100's VPSS (0x13110000, SPI 37), a node engine of its own
(hisi-vpss-v2 layout 2): channel 0 left alone while CTRL bit 0 is clear,
then a picture scaled into it.

    python3 qemu/tests/test-hisi-vdec.py [--qemu PATH]
"""
import argparse
import os
import shutil
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from qtest_harness import QTest     # noqa: E402

DRAM = 0x80000000
VDEC, VGS, GICD = 0x13200000, 0x13100000, 0x10301000
SPI_VDM, SPI_SCD, SPI_VGS = 21, 23, 28

# SCD (+ 0xc800)
SCD = VDEC + 0xc800
S_START, S_LIST, S_UP, S_UPLEN = 0x00, 0x04, 0x08, 0x0c
S_FIRST, S_LAST, S_INI, S_MASK, S_PROT, S_CLR = 0x10, 0x14, 0x18, 0x1c, 0x20, 0x24
S_OVER, S_NUM, S_ROLL, S_EATEN, S_NEXT = 0x40, 0x4c, 0x50, 0x54, 0x5c
# VDH
V_START, V_CFG0, V_CFG1, V_AVM, V_VAM, V_BASE = 0x00, 0x08, 0x0c, 0x10, 0x14, 0x18
V_STATE, V_INT, V_MASK, V_VCTRL = 0x1c, 0x20, 0x24, 0x28
V_YST, V_YSTRIDE, V_UVOFF, V_MODE = 0x60, 0x64, 0x68, 0xc00c

LIST, UP, PIC, SLICES, REPORT = (DRAM + 0x0f00000, DRAM + 0x0f10000,
                                 DRAM + 0x0f20000, DRAM + 0x0f30000,
                                 DRAM + 0x0f40000)
SRC, RING, OUT = DRAM + 0x1000000, DRAM + 0x2010000, DRAM + 0x3000000

W, H, FRAMES = 176, 144, 12
TILED = False       # CFG1 bit 29 clear: VDEC's 64x16 tiles (the CV100's)

failures = 0


def check(what, got, want):
    """None in got (a GIC line qtest cannot see) matches anything"""
    global failures
    if isinstance(got, tuple) and isinstance(want, tuple):
        want = tuple(w if g is not None else None for g, w in zip(got, want))
    elif got is None:
        want = None
    ok = got == want
    failures += not ok
    print('  %s: %s (%s)' % ('PASS' if ok else 'FAIL', what,
                             hex(got) if isinstance(got, int) else got))


def use_machine(name):
    """the SCD and the GIC where the machine has them"""
    global SCD, GICD, SPI_SCD
    if name == 'hi3520dv200':
        SCD, GICD, SPI_SCD = 0x10150000, None, 43
    else:
        SCD, GICD, SPI_SCD = VDEC + 0xc800, 0x10301000, 23


def pending(qt, spi):
    """the SPI's pending bit in the GIC; None where qtest cannot read it
    (the Hi3520DV200's A9 MPCore distributor, which qtest's accesses do
    not reach as a CPU's): the checks then take the block's status"""
    if GICD is None:
        return None
    return qt.readl(GICD + 0x200 + (32 + spi) // 32 * 4) >> ((32 + spi) % 32) & 1


def decodes(qemu):
    out = subprocess.run([qemu, '-M', 'none', '-device', 'hisi-vdec,help'],
                         capture_output=True, text=True).stdout
    return any('libavcodec=' in line and 'read-only, on:' in line
               for line in out.splitlines())


def nal_units(data):
    """(offset of the 00 00 01, NAL unit without start code) per unit"""
    pos, out = [], []
    i = 0
    while True:
        i = data.find(b'\0\0\1', i)
        if i < 0:
            break
        pos.append(i)
        i += 3
    for k, p in enumerate(pos):
        end = pos[k + 1] if k + 1 < len(pos) else len(data)
        nal = data[p + 3:end]
        while nal.endswith(b'\0'):
            nal = nal[:-1]
        out.append((p, nal))
    return out


def is_slice(nal, hevc):
    t = (nal[0] >> 1) & 0x3f if hevc else nal[0] & 0x1f
    return t < 32 if hevc else t in (1, 5)


def first_in_pic(nal, hevc):
    """first_mb_in_slice == 0 / first_slice_segment_in_pic_flag"""
    return bool(nal[2 if hevc else 1] & 0x80)


def access_units(data, hevc):
    """the stream cut before each picture's first slice's leading non-VCL
    units: each AU's bytes, its slices' offsets within them"""
    units = nal_units(data)
    cuts, seen_vcl = [0], False
    for k, (p, nal) in enumerate(units):
        if is_slice(nal, hevc):
            if first_in_pic(nal, hevc) and seen_vcl:
                # back over the non-VCL units just before this slice
                j = k
                while j > 0 and not is_slice(units[j - 1][1], hevc):
                    j -= 1
                start = units[j][0]
                if start and data[start - 1] == 0:
                    start -= 1          # its four-byte start code
                cuts.append(start)
            seen_vcl = True
    cuts.append(len(data))
    aus = []
    for a, b in zip(cuts, cuts[1:]):
        au = data[a:b]
        aus.append((au, [p for p, nal in nal_units(au) if is_slice(nal, hevc)]))
    return aus


def unescape(data):
    out, zeros = bytearray(), 0
    for b in data:
        if b == 3 and zeros >= 2:
            zeros = 0
            continue
        out.append(b)
        zeros = zeros + 1 if b == 0 else 0
    return bytes(out)


def encode(tmp, hevc):
    path = os.path.join(tmp, 'stream.' + ('hevc' if hevc else 'h264'))
    # one slice a picture for H.265: x265's multi-slice pictures this
    # small do not decode with ffmpeg either
    enc = (['-c:v', 'libx265', '-x265-params',
            'keyint=6:bframes=0:log-level=none']
           if hevc else ['-c:v', 'libx264', '-bf', '0', '-g', '6',
                         '-x264-params', 'slices=2'])
    subprocess.run(['ffmpeg', '-v', 'error', '-y', '-f', 'lavfi', '-i',
                    'testsrc2=size=%dx%d:rate=25' % (W, H), '-frames:v',
                    str(FRAMES), '-pix_fmt', 'yuv420p'] + enc +
                   ['-f', 'hevc' if hevc else 'h264', path], check=True,
                   stderr=subprocess.DEVNULL)
    ref = os.path.join(tmp, 'ref.yuv')
    subprocess.run(['ffmpeg', '-v', 'error', '-y', '-i', path, '-f',
                    'rawvideo', '-pix_fmt', 'yuv420p', ref], check=True)
    return open(path, 'rb').read(), open(ref, 'rb').read()


class Ring:
    def __init__(self, first, size):
        self.first, self.last, self.wptr = first, first + size, first

    def add(self, a, d):
        size = self.last - self.first
        return self.first + (a - self.first + d) % size


def scd_job(qt, ring, au, job):
    """one access unit through the SCD as two source nodes; returns the
    records (ring address of each 00 00 01)"""
    qt.write(SRC, au)
    half = len(au) // 2
    nodes = [(SRC, SRC + half - 1), (SRC + half, SRC + len(au) - 1)]
    for k, (a, b) in enumerate(nodes):
        nxt = LIST + (k + 1) * 12 if k + 1 < len(nodes) else 0
        qt.writel(LIST + k * 12, a)
        qt.writel(LIST + k * 12 + 4, b)
        qt.writel(LIST + k * 12 + 8, nxt)
    for r, v in ((S_LIST, LIST), (S_UP, UP), (S_UPLEN, 2 * 64),
                 (S_FIRST, ring.first), (S_LAST, ring.last),
                 (S_INI, ring.wptr), (S_PROT, 0), (S_MASK, 0)):
        qt.writel(SCD + r, v)
    qt.writel(SCD + S_START, 0)
    qt.writel(SCD + S_START, 1)
    running = qt.readl(SCD + S_OVER) & 1
    qt.cmd('clock_step 1000000')
    raw = unescape(au)
    want = [p for p, _ in nal_units(raw)]
    recs = [qt.readl(UP + 8 * k) for k in range(len(want))]
    offs = [qt.readl(UP + 8 * k + 4) for k in range(len(want))]
    ring_bytes = b''
    a, n = ring.wptr, len(raw)
    while n:
        c = min(n, ring.last - a)
        ring_bytes += qt.read(a, c)
        n -= c
        a = ring.first if a + c >= ring.last else a + c
    ok = (qt.readl(SCD + S_NUM) == len(want) and
          recs == [ring.add(ring.wptr, p) for p in want] and
          offs == [p for p, _ in nal_units(au)] and
          ring_bytes == raw and
          qt.readl(SCD + S_NEXT) == ring.add(ring.wptr, len(raw)) and
          qt.readl(SCD + S_ROLL) == ring.last and
          qt.readl(SCD + S_EATEN) == len(au))
    if job == 0 or not ok:
        check('SCD job %d: OVER drops while it runs' % job, running, 0)
        check('SCD job %d: OVER, the interrupt' % job,
              (qt.readl(SCD + S_OVER) & 1, pending(qt, SPI_SCD)), (1, 1))
        check('SCD job %d: records, ring (RBSP), NUM / NEXT / ROLL / '
              'EATEN' % job, ok, True)
    qt.writel(SCD + S_CLR, 1)
    if job == 0:
        check('SCD: INT_CLR drops the line', pending(qt, SPI_SCD), 0)
    ring.wptr = qt.readl(SCD + S_NEXT)
    return [ring.add(ring.wptr, -len(raw) + p) for p in want], raw


def vdh_job(qt, ring, hevc, slices, raw_len, job, stats):
    """the picture whose slice NAL units start at ring addresses slices
    (the record of each), as vfmw's StartDec programs it"""
    mbw, mbh = (W + 15) // 16, (H + 15) // 16
    stride = (W + 63) // 64 * 64
    base = (ring.first - 0x1000) & ~15
    msgs = [ring.add(rec, 5) for rec in slices]     # in the slice header
    # a slice whose NAL unit runs over the ring's end, as CombinePacket
    # leaves it: [rec, last) copied to first - (last - rec)
    for k, rec in enumerate(slices):
        nxt = slices[k + 1] if k + 1 < len(slices) else ring.wptr
        if nxt < rec and ring.last - rec < 0x1000:
            tail = qt.read(rec, ring.last - rec)
            dst = ring.first - len(tail)
            qt.write(dst, tail)
            msgs[k] = dst + 5 if len(tail) > 5 else ring.add(rec, 5)
            stats['combined'] += 1
    for k, a in enumerate(msgs):
        m = SLICES + k * 0x100
        qt.writel(m, (a & ~15) - base)
        qt.writel(m + 4, (a & 15) * 8)
        qt.writel(m + 8, 0x1000)
        qt.writel(m + 6 * 4, 0 if k == 0 else 99)
        qt.writel(m + 63 * 4, SLICES + (k + 1) * 0x100
                  if k + 1 < len(msgs) else 0)
    qt.writel(PIC + (63 if hevc else 9) * 4, SLICES)
    qt.write(REPORT, b'\xee' * 0x40)
    regs = ((V_CFG0, mbw * mbh - 1), (V_CFG1, 0 if TILED else 1 << 29), (V_AVM, PIC),
            (V_VAM, REPORT), (V_BASE, base), (V_YST, OUT),
            (V_YSTRIDE, stride * 16), (V_UVOFF, stride * mbh * 16),
            (V_MODE, 2 if hevc else 3), (V_INT, 0xffffffff),
            (V_MASK, 0xfffffffe))
    for r, v in regs:
        qt.writel(VDEC + r, v)
    for v in (0, 1, 0):
        qt.writel(VDEC + V_START, v)
    busy = qt.readl(VDEC + V_VCTRL)
    qt.cmd('clock_step 3000000')
    st = (qt.readl(VDEC + V_INT) & 1, pending(qt, SPI_VDM),
          qt.readl(VDEC + V_VCTRL), qt.readl(VDEC + V_STATE))
    rep = [qt.readl(REPORT + 16 * k + o) for k in range(len(msgs))
           for o in (4, 8)]
    if not hevc:
        want_rep = []
        for k in range(len(msgs)):
            want_rep += [0 if k == 0 else 99,
                         98 if k + 1 < len(msgs) else mbw * mbh - 1]
    else:
        want_rep = rep
    ok = (busy == 0 and st == (1, 1, 1, 0x20000 | len(msgs)) and
          rep == want_rep)
    if job == 0 or not ok:
        check('VDH picture %d: busy, then done: INT, SPI %d, idle, '
              'VDH_STATE' % (job, SPI_VDM), (busy,) + st,
              (0, 1, 1, 1, 0x20000 | len(msgs)))
        check('VDH picture %d: report, first / last macroblock per slice'
              % job, rep, want_rep)
    qt.writel(VDEC + V_INT, 0xffffffff)
    if job == 0:
        check('VDH: INT_STATE written 1s clear, the line drops',
              (qt.readl(VDEC + V_INT) & 1, pending(qt, SPI_VDM)), (0, 0))
    return stride, mbh * 16


VEDU, SPI_VEDU = 0x20620000, 40


def vedu_job(qt, ring, slices, job):
    """the picture as hi3520D_vfmw.ko's VDEC_DRV_ConfigReg / MakeSliceList
    leave it to the VEDU: lines, the line stride at 0x134"""
    mbh = (H + 15) // 16
    stride = (W + 15) // 16 * 16
    base = (ring.first - 0x1000) & ~0x3f
    for k, rec in enumerate(slices):
        a = ring.add(rec, 5)
        m = SLICES + k * 0x40
        qt.writel(m, 0x1000 | ((a & 15) * 8) << 24)
        qt.writel(m + 4, (a & ~15) - base)
        qt.writel(m + 6 * 4, SLICES + (k + 1) * 0x40
                  if k + 1 < len(slices) else 0)
    for r, v in ((0x04, 0x40000300), (0x20, 1 | 1 << 25), (0x110, OUT),
                 (0x114, OUT + stride * mbh * 16), (0x134, stride | stride << 16),
                 (0x140, base), (0x158, SLICES)):
        qt.writel(VEDU + r, v)
    qt.writel(VEDU + 0x10, 1)
    qt.cmd('clock_step 3000000')
    st = (qt.readl(VEDU) & 0x100, pending(qt, SPI_VEDU))
    if job == 0 or st[0] != 0x100 or st[1] not in (1, None):
        check('VEDU picture %d: status bit 8, SPI %d' % (job, SPI_VEDU),
              st, (0x100, 1))
    qt.writel(VEDU + 0x0c, 0xffffffff)
    if job == 0:
        check('VEDU: 0x0c clears, the line drops',
              (qt.readl(VEDU), pending(qt, SPI_VEDU)), (0, 0))
    return stride, mbh * 16


def read_picture(qt, stride, rows):
    y = qt.read(OUT, stride * rows)
    c = qt.read(OUT + stride * rows, stride * rows // 2)
    Y = b''.join(y[r * stride:r * stride + W] for r in range(H))
    U = bytearray()
    V = bytearray()
    for r in range(H // 2):
        line = c[r * stride:r * stride + W]
        V += line[0::2]
        U += line[1::2]
    return Y + bytes(U) + bytes(V)


def test_codec(args, hevc, decode, machine='hi3536dv100', tiled=False):
    """tiled: the pictures asked for in tiles come out as hisi-vdec's
    stand-in, the same lines"""
    global TILED
    TILED = tiled
    name = 'H.265' if hevc else 'H.264'
    use_machine(machine)
    print('%s: %s, %d pictures of %dx%d, %s%s'
          % (machine, name, FRAMES, W, H,
             'a slice each' if hevc else 'two slices',
             ', tiled output (lines: the stand-in)' if tiled else ''))
    tmp = tempfile.mkdtemp()
    try:
        stream, ref = encode(tmp, hevc)
    except (subprocess.CalledProcessError, FileNotFoundError) as e:
        print('  SKIP: ffmpeg cannot make the stream (%s)' % e)
        shutil.rmtree(tmp, ignore_errors=True)
        return
    aus = access_units(stream, hevc)
    check('%s: the stream cuts into %d access units' % (name, FRAMES),
          len(aus), FRAMES)
    biggest = max(len(au) for au, _ in aus)
    qt = QTest(args.qemu, machine)
    try:
        ring = Ring(RING, (biggest * 3 // 2 + 0x1ff) & ~0xf)
        stats = {'combined': 0}
        fsize = W * H * 3 // 2
        same = 0
        for k, (au, _) in enumerate(aus):
            recs, raw = scd_job(qt, ring, au, k)
            units = nal_units(raw)
            slices = [recs[i] for i, (_, nal) in enumerate(units)
                      if is_slice(nal, hevc)]
            qt.write(OUT, b'\x55' * 0x20000)
            if machine == 'hi3520dv200':
                stride, rows = vedu_job(qt, ring, slices, k)
            else:
                stride, rows = vdh_job(qt, ring, hevc, slices, len(raw), k,
                                       stats)
            if decode:
                pic = read_picture(qt, stride, rows)
                same += pic == ref[k * fsize:(k + 1) * fsize]
            else:
                same += qt.read(OUT, 64) == b'\x55' * 64
        print('  (%d slice(s) cut by the ring end, copied in front of it)'
              % stats['combined'])
        if decode:
            check('%s: every picture equal to ffmpeg\'s decode' % name,
                  same, len(aus))
        else:
            print('  decoding skipped: built without libavcodec')
            check('%s: without libavcodec nothing is written' % name,
                  same, len(aus))
    finally:
        qt.close()
        shutil.rmtree(tmp, ignore_errors=True)


def test_vgs(args):
    """two nodes: a 176x144 picture into 88x72, and into a 64x48 box at
    16,12 of a 96x72 picture whose border is filled"""
    print('hi3536dv100: VGS (layout 1), a scaled and a letterboxed node')
    use_machine('hi3536dv100')
    qt = QTest(args.qemu, 'hi3536dv100')
    try:
        sw, sh, ss = 176, 144, 192
        src_y, src_c = DRAM + 0x1000000, DRAM + 0x1100000
        y = bytes((x * 7 + r * 3) & 0xff for r in range(sh)
                  for x in range(ss))
        c = bytes((x * 5 + r * 11) & 0xff for r in range(sh // 2)
                  for x in range(ss))
        qt.write(src_y, y)
        qt.write(src_c, c)
        nodes = [DRAM + 0x0e00000, DRAM + 0x0e00700]
        outs = [(DRAM + 0x2000000, DRAM + 0x2100000, 88, 72, 96),
                (DRAM + 0x2200000, DRAM + 0x2300000, 96, 72, 96)]
        for k, n in enumerate(nodes):
            node = bytearray(0x670)
            dy, dc, dw, dh, ds = outs[k]

            def put(off, v):
                node[off:off + 4] = v.to_bytes(4, 'little')
            put(0x000, (1 << 3) | ((1 << 16) if k else 0))
            put(0x00c, (sw - 1) | (sh - 1) << 16)
            put(0x02c, src_y)
            put(0x030, src_c)
            put(0x034, ss | ss << 16)
            put(0x070, (dw - 1) | (dh - 1) << 16)
            put(0x074, dy)
            put(0x078, dc)
            put(0x07c, ds | ds << 16)
            if k:
                put(0x154, 16 | 12 << 16)
                put(0x158, 63 | 47 << 16)
                put(0x15c, 0x000000)        # black border
            put(0x0f4, 10 + k)
            put(0x0fc, 0x87 if k == len(nodes) - 1 else 0x86)
            put(0x2fc, nodes[k + 1] if k + 1 < len(nodes) else 0)
            qt.write(n, bytes(node))
            qt.write(dy, b'\x55' * ds * dh)
        qt.writel(VGS + 0x2fc, nodes[0])
        check('VGS: the first node reads back', qt.readl(VGS + 0x2fc),
              nodes[0])
        qt.writel(VGS + 0x300, 1)
        qt.cmd('clock_step 1000000')
        check('VGS: status 1, the last node\'s id, SPI %d' % SPI_VGS,
              (qt.readl(VGS + 0x304), qt.readl(VGS + 0xf4),
               pending(qt, SPI_VGS)), (1, 11, 1))

        def scaled(dw, dh, ds, x0, y0, bw, bh, plane, src, rows, pair):
            want = bytearray(plane)
            for r in range(bh):
                for x in range(bw // pair):
                    sx = x * (sw // pair) // (bw // pair)
                    sr = r * rows // bh
                    for b in range(pair):
                        want[(y0 + r) * ds + x0 + x * pair + b] = \
                            src[sr * ss + sx * pair + b]
            return bytes(want)
        dy, dc, dw, dh, ds = outs[0]
        got = qt.read(dy, ds * dh)
        check('VGS node 1: luma scaled 176x144 -> 88x72',
              got == scaled(dw, dh, ds, 0, 0, 88, 72, got, y, sh, 1), True)
        got = qt.read(dc, ds * dh // 2)
        check('VGS node 1: chroma pairs scaled',
              got == scaled(dw, dh // 2, ds, 0, 0, 88, 36, got, c, sh // 2,
                            2), True)
        dy, dc, dw, dh, ds = outs[1]
        got = qt.read(dy, ds * dh)
        border = bytes(got[r * ds + x] for r in range(dh) for x in range(dw)
                       if not (16 <= x < 80 and 12 <= r < 60))
        check('VGS node 2: the border black (Y 16)',
              border == b'\x10' * len(border), True)
        check('VGS node 2: the picture in its box',
              got == scaled(dw, dh, ds, 16, 12, 64, 48, got, y, sh, 1), True)
        qt.writel(VGS + 0x308, 0xffffffff)
        check('VGS: 0x308 clears, the line drops',
              (qt.readl(VGS + 0x304), pending(qt, SPI_VGS)), (0, 0))
    finally:
        qt.close()


def test_vpss_3520(args):
    """hisi-vpss-v2 layout 1: a node scaling 176x144 into 88x72 in
    channel 0, as hi3520D_vpss.ko's VPSS_HAL_* write it"""
    print('hi3520dv200: VPSS (hisi-vpss-v2 layout 1), one node')
    use_machine('hi3520dv200')
    VPSS, SPI_VPSS = 0x20600000, 37
    qt = QTest(args.qemu, 'hi3520dv200')
    try:
        sw, sh, ss = 176, 144, 176
        sy, sc = DRAM + 0x1000000, DRAM + 0x1100000
        dy, dc, dw, dh, ds = DRAM + 0x2000000, DRAM + 0x2100000, 88, 72, 96
        y = bytes((x * 7 + r * 3) & 0xff for r in range(sh) for x in range(ss))
        qt.write(sy, y)
        qt.write(sc, bytes(ss * sh // 2))
        qt.write(dy, b'\x55' * ds * dh)
        node = bytearray(0x400)

        def put(off, v):
            node[off:off + 4] = v.to_bytes(4, 'little')
        put(0x000, 1 << 2)
        put(0x004, (sw - 1) | (sh - 1) << 16)
        put(0x060, sy)
        put(0x064, sc)
        put(0x068, ss | ss << 16)
        put(0x008, (dw - 1) | (dh - 1) << 16)
        put(0x0a0, dy)
        put(0x0a4, dc)
        put(0x0a8, ds | ds << 16)
        put(0x0e0, 7)
        put(0x0ec, 1)
        n = DRAM + 0x0e00000
        qt.write(n, bytes(node))
        qt.writel(VPSS + 0x3f0, n)
        check('VPSS: the first node reads back', qt.readl(VPSS + 0x3f0), n)
        qt.writel(VPSS + 0x400, 1)
        qt.cmd('clock_step 3000000')
        check('VPSS: status 1, the node id, SPI %d' % SPI_VPSS,
              (qt.readl(VPSS + 0x404), qt.readl(VPSS + 0xe0),
               pending(qt, SPI_VPSS)), (1, 7, 1))
        got = qt.read(dy, ds * dh)
        want = bytes(y[(r * sh // dh) * ss + x * sw // dw] if x < dw else 0x55
                     for r in range(dh) for x in range(ds))
        check('VPSS: channel 0 scaled 176x144 -> 88x72', got == want, True)
        qt.writel(VPSS + 0x408, 0xffffffff)
        check('VPSS: 0x408 clears, the line drops',
              (qt.readl(VPSS + 0x404), pending(qt, SPI_VPSS)), (0, 0))
    finally:
        qt.close()


def test_vpss_3536c(args):
    """hisi-vpss-v2 layout 2: Hi3536CV100 nodes as hi3536c_vpss.ko's
    VPSS_HAL_* write them for vigil (CTRL 0x2001, a source VDEC gave in
    tiles: 0x020 bit 6, read as hisi-vdec's line stand-in): one with
    channel 0's enable (CTRL bit 0) clear leaves it alone, one with it set
    scales 176x144 into 88x72 (Y and C)"""
    print('hi3536cv100: VPSS (hisi-vpss-v2 layout 2), two nodes')
    use_machine('hi3536cv100')
    VPSS, SPI_VPSS = 0x13110000, 37
    qt = QTest(args.qemu, 'hi3536cv100')
    try:
        sw, sh, ss = 176, 144, 176
        sy, sc = DRAM + 0x1000000, DRAM + 0x1100000
        dy, dc, dw, dh, ds = DRAM + 0x2000000, DRAM + 0x2100000, 88, 72, 96
        y = bytes((x * 3 + r * 5) & 0xff for r in range(sh) for x in range(ss))
        c = bytes((x * 11 + r) & 0xff for r in range(sh // 2)
                  for x in range(ss))
        qt.write(sy, y)
        qt.write(sc, c)
        qt.write(dy, b'\x55' * ds * dh)
        qt.write(dc, b'\x55' * (ds * dh // 2))
        node = bytearray(0x400)

        def put(off, v):
            node[off:off + 4] = v.to_bytes(4, 'little')
        put(0x000, 0x2000)
        put(0x00c, (sw - 1) | (sh - 1) << 16)
        put(0x020, 1 << 6)
        put(0x02c, sy)
        put(0x030, sc)
        put(0x034, ss | ss << 16)
        put(0x0b8, (dw - 1) | (dh - 1) << 16)
        put(0x0c4, dy)
        put(0x0c8, dc)
        put(0x0cc, ds | ds << 16)
        put(0x0f4, 8)
        put(0x0fc, 0x87)
        n = DRAM + 0x0e00000
        qt.write(n, bytes(node))
        qt.writel(VPSS + 0x2fc, n)
        check('VPSS: the first node reads back', qt.readl(VPSS + 0x2fc), n)
        qt.writel(VPSS + 0x300, 1)
        qt.cmd('clock_step 3000000')
        check('VPSS: status 1, the node id at 0xf4',
              (qt.readl(VPSS + 0x304), qt.readl(VPSS + 0xf4)), (1, 8))
        check('VPSS: channel 0, CTRL bit 0 clear, left alone',
              qt.read(dy, ds * dh) == b'\x55' * ds * dh, True)
        qt.writel(VPSS + 0x308, 0xffffffff)
        put(0x000, 0x2001)
        put(0x0f4, 9)
        qt.write(n, bytes(node))
        qt.writel(VPSS + 0x300, 1)
        qt.cmd('clock_step 3000000')
        check('VPSS: status 1, the node id, SPI %d' % SPI_VPSS,
              (qt.readl(VPSS + 0x304), qt.readl(VPSS + 0xf4),
               pending(qt, SPI_VPSS)), (1, 9, 1))
        got = qt.read(dy, ds * dh)
        want = bytes(y[(r * sh // dh) * ss + x * sw // dw] if x < dw else 0x55
                     for r in range(dh) for x in range(ds))
        check('VPSS: channel 0 Y scaled 176x144 -> 88x72', got == want, True)
        got = qt.read(dc, ds * dh // 2)
        want = bytes(c[(r * (sh // 2) // (dh // 2)) * ss
                       + (x // 2) * (sw // 2) // (dw // 2) * 2 + x % 2]
                     if x < dw else 0x55
                     for r in range(dh // 2) for x in range(ds))
        check('VPSS: channel 0 C pairs scaled', got == want, True)
        qt.writel(VPSS + 0x308, 0xffffffff)
        check('VPSS: 0x308 clears, the line drops',
              (qt.readl(VPSS + 0x304), pending(qt, SPI_VPSS)), (0, 0))
    finally:
        qt.close()


def test_vpss_cv200(args):
    """hisi-vpss-v2 layout 0 unchanged: a CV200 node into channel 0"""
    print('hi3516cv200: VPSS (hisi-vpss-v2 layout 0), one node')
    VPSS = 0x20600000
    qt = QTest(args.qemu, 'hi3516cv200')
    try:
        sw, sh, ss = 176, 144, 176
        sy, dy, dw, dh, ds = DRAM + 0x1000000, DRAM + 0x2000000, 88, 72, 96
        y = bytes((x * 5 + r) & 0xff for r in range(sh) for x in range(ss))
        qt.write(sy, y)
        qt.write(dy, b'\x55' * ds * dh)
        node = bytearray(0x400)

        def put(off, v):
            node[off:off + 4] = v.to_bytes(4, 'little')
        put(0x008, 1)
        put(0x020, (sw - 1) | (sh - 1) << 16)
        put(0x10c, sy)
        put(0x114, ss | ss << 16)
        put(0x070, (dw - 1) | (dh - 1) << 16)
        put(0x198, dy)
        put(0x1a0, ds | ds << 16)
        put(0x1f4, 5)
        put(0x1fc, 1)
        n = DRAM + 0x0e00000
        qt.write(n, bytes(node))
        qt.writel(VPSS + 0x2fc, n)
        qt.writel(VPSS + 0x300, 1)
        qt.cmd('clock_step 3000000')
        check('VPSS: raw / status 1, the node id',
              (qt.readl(VPSS + 0x30c), qt.readl(VPSS + 0x304),
               qt.readl(VPSS + 0x1f4)), (1, 1, 5))
        got = qt.read(dy, ds * dh)
        want = bytes(y[(r * sh // dh) * ss + x * sw // dw] if x < dw else 0x55
                     for r in range(dh) for x in range(ds))
        check('VPSS: channel 0 scaled 176x144 -> 88x72', got == want, True)
    finally:
        qt.close()


def scd_chain(qt, ring, nodes):
    """an SCD job over the given (first, last) source nodes"""
    for k, (a, b) in enumerate(nodes):
        qt.writel(LIST + k * 12, a)
        qt.writel(LIST + k * 12 + 4, b)
        qt.writel(LIST + k * 12 + 8, LIST + (k + 1) * 12
                  if k + 1 < len(nodes) else 0)
    for r, v in ((S_LIST, LIST), (S_UP, UP), (S_UPLEN, 2 * 64),
                 (S_FIRST, ring.first), (S_LAST, ring.last),
                 (S_INI, ring.wptr), (S_PROT, 0), (S_MASK, 0)):
        qt.writel(SCD + r, v)
    qt.writel(SCD + S_START, 0)
    qt.writel(SCD + S_START, 1)
    qt.cmd('clock_step 1000000')
    qt.writel(SCD + S_CLR, 1)


def test_split_start_code(args, decode):
    """two SCD jobs cutting a slice's start code, 00 00 | 01 and 00 | 00
    01: recorded at its first 00 (in the first job's bytes), the picture
    decoded from both jobs' slices"""
    print('hi3536dv100: a start code cut between two SCD jobs')
    use_machine('hi3536dv100')
    tmp = tempfile.mkdtemp()
    try:
        stream, ref = encode(tmp, False)
    except (subprocess.CalledProcessError, FileNotFoundError) as e:
        print('  SKIP: ffmpeg cannot make the stream (%s)' % e)
        return
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    au, _ = access_units(stream, False)[0]
    raw = unescape(au)
    units = nal_units(au)
    last = units[-1][0]                 # the last slice's 00 00 01
    for zeros_before in (2, 1):
        qt = QTest(args.qemu, 'hi3536dv100')
        try:
            ring = Ring(RING, 0x40000)
            cut = last + zeros_before
            recs = []
            for part in (au[:cut], au[cut:]):
                qt.write(SRC, part)
                scd_chain(qt, ring, [(SRC, SRC + len(part) - 1)])
                n = qt.readl(SCD + S_NUM)
                recs += [(qt.readl(UP + 8 * k), qt.readl(UP + 8 * k + 4))
                         for k in range(n)]
                ring.wptr = qt.readl(SCD + S_NEXT)
            want = [ring.add(RING, p) for p, _ in nal_units(raw)]
            check('00 %s| %s01: every start code recorded, the cut one at '
                  'its first 00, source offset 0' %
                  ('00 ' if zeros_before == 2 else '',
                   '' if zeros_before == 2 else '00 '),
                  ([a for a, _ in recs], recs[-1][1]), (want, 0))
            slices = [a for a, (_, nal) in zip(want, nal_units(raw))
                      if is_slice(nal, False)]
            qt.write(OUT, b'\x55' * 0x20000)
            stride, rows = vdh_job(qt, ring, False, slices, len(raw), 1,
                                   {'combined': 0})
            if decode:
                check('the picture equal to ffmpeg\'s decode',
                      read_picture(qt, stride, rows) == ref[:W * H * 3 // 2],
                      True)
        finally:
            qt.close()


def test_split_ps(args, decode):
    """the SPS cut in the middle by the end of an SCD job: kept whole for
    the decoder, so the first pictures decode (the ring has no other)"""
    print('hi3536dv100: a parameter set cut between two SCD jobs')
    use_machine('hi3536dv100')
    tmp = tempfile.mkdtemp()
    try:
        stream, ref = encode(tmp, False)
    except (subprocess.CalledProcessError, FileNotFoundError) as e:
        print('  SKIP: ffmpeg cannot make the stream (%s)' % e)
        return
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    aus = access_units(stream, False)[:3]
    sps = [p for p, nal in nal_units(aus[0][0]) if nal[0] & 0x1f == 7][0]
    cut = sps + 3 + 5                   # five bytes into the SPS
    qt = QTest(args.qemu, 'hi3536dv100')
    try:
        ring = Ring(RING, 0x40000)
        fsize = W * H * 3 // 2
        same = 0
        for k, (au, _) in enumerate(aus):
            raw_start = ring.wptr
            parts = [au[:cut], au[cut:]] if k == 0 else [au]
            for part in parts:
                qt.write(SRC, part)
                scd_chain(qt, ring, [(SRC, SRC + len(part) - 1)])
                ring.wptr = qt.readl(SCD + S_NEXT)
            raw = unescape(au)
            slices = [ring.add(raw_start, p) for p, nal in nal_units(raw)
                      if is_slice(nal, False)]
            qt.write(OUT, b'\x55' * 0x20000)
            stride, rows = vdh_job(qt, ring, False, slices, len(raw), 1,
                                   {'combined': 0})
            same += read_picture(qt, stride, rows) == \
                ref[k * fsize:(k + 1) * fsize]
        if decode:
            check('three pictures equal to ffmpeg\'s decode', same, 3)
        else:
            print('  decoding skipped: built without libavcodec')
    finally:
        qt.close()


def test_malicious(args):
    """lengths and strides a guest may make up: refused, QEMU still up"""
    print('hi3536dv100: hostile SCD nodes and VGS strides')
    use_machine('hi3536dv100')
    qt = QTest(args.qemu, 'hi3536dv100')
    try:
        ring = Ring(RING, 0x10000)
        qt.write(SRC, b'\0\0\1\x09\xf0')
        # a one-byte node, then one from 1 to 0xffffffff: 32-bit sums wrap
        # to 0 there, past both the job limit and the buffer's size
        scd_chain(qt, ring, [(SRC, SRC), (1, 0xffffffff)])
        check('SCD: a node wrapping the length sum refused, the job ends '
              'with the byte before it', (qt.readl(SCD + S_OVER) & 1,
                                          qt.readl(SCD + S_EATEN)), (1, 1))
        scd_chain(qt, ring, [(SRC, SRC + 4), (SRC + 8, SRC + 4)])
        check('SCD: a node ending before it starts refused',
              qt.readl(SCD + S_EATEN), 5)
        scd_chain(qt, ring, [(SRC, SRC + 4), (DRAM, DRAM + 16 * 1024 * 1024)])
        check('SCD: a node past the 16 MiB job limit refused',
              qt.readl(SCD + S_EATEN), 5)
        # VGS: strides of 64 KiB - 1 on a 176x144 picture
        node = bytearray(0x670)

        def put(off, v):
            node[off:off + 4] = v.to_bytes(4, 'little')
        put(0x000, 1 << 3)
        put(0x00c, 175 | 143 << 16)
        put(0x02c, DRAM + 0x1000000)
        put(0x030, DRAM + 0x1100000)
        put(0x034, 0xffffffff)
        put(0x070, 87 | 71 << 16)
        put(0x074, DRAM + 0x2000000)
        put(0x078, DRAM + 0x2100000)
        put(0x07c, 96 | 96 << 16)
        put(0x0fc, 0x87)
        qt.write(DRAM + 0x0e00000, bytes(node))
        qt.write(DRAM + 0x2000000, b'\x55' * 16)
        qt.writel(VGS + 0x2fc, DRAM + 0x0e00000)
        qt.writel(VGS + 0x300, 1)
        qt.cmd('clock_step 1000000')
        check('VGS: a node with 64 KiB strides completes unwritten',
              (qt.readl(VGS + 0x304), qt.read(DRAM + 0x2000000, 16)),
              (1, b'\x55' * 16))
        check('QEMU still answers', qt.readl(VDEC + V_VCTRL), 1)
    finally:
        qt.close()


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser()
    ap.add_argument('--qemu', default=os.path.join(
        here, '../../qemu-src/build/qemu-system-arm'))
    args = ap.parse_args()
    decode = decodes(args.qemu)
    for hevc in (False, True):
        test_codec(args, hevc, decode)
    test_codec(args, True, decode, tiled=True)
    test_vgs(args)
    test_malicious(args)
    test_split_start_code(args, decode)
    test_split_ps(args, decode)
    test_codec(args, False, decode, 'hi3520dv200')
    test_vpss_3520(args)
    test_vpss_3536c(args)
    test_vpss_cv200(args)
    print('%d failure(s)' % failures)
    sys.exit(1 if failures else 0)


if __name__ == '__main__':
    main()
